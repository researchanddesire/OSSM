"""Hardware evidence reaches storage through the dashboard, never a Supabase credential."""
import io
import json
import os
from pathlib import Path
import re
import sys
import tempfile
import unittest
from unittest.mock import MagicMock, patch
from urllib.error import HTTPError

import hil_evidence as evidence

WORKFLOWS = Path(__file__).resolve().parents[1] / 'workflows'
OIDC = {'ACTIONS_ID_TOKEN_REQUEST_URL': 'https://token.example/issue?api-version=2.0',
        'ACTIONS_ID_TOKEN_REQUEST_TOKEN': 'request-token'}


class Response(io.BytesIO):
    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class Dashboard:
    """Stands in for the token issuer, the dashboards and signed storage URLs."""

    def __init__(self, *deployed):
        self.deployed = {evidence.DASHBOARDS[name] for name in deployed}
        self.requests = []

    def open(self, request, timeout=None):
        self.requests.append(request)
        url = request.full_url
        if url.startswith('https://token.example/'):
            return Response(json.dumps({'value': 'oidc:' + url.rsplit('audience=', 1)[1]}).encode())
        if url.startswith('https://storage.example/'):
            return Response(b'{}')
        origin = url.removesuffix(evidence.EVIDENCE_PATH)
        if origin not in self.deployed:
            raise HTTPError(url, 404, 'Not Found', {}, io.BytesIO(b'<html></html>'))
        if not request.get_header('Authorization'):
            raise HTTPError(url, 401, 'Unauthorized', {},
                            io.BytesIO(b'{"error":"GitHub Actions credentials required"}'))
        body = json.loads(request.data)
        name = body['files'][0]
        file = ({'name': name, 'uploadUrl': f'https://storage.example/upload/{name}?token=t'}
                if body['action'] == 'upload' else {'name': name, 'url': f'https://storage.example/read/{name}'})
        return Response(json.dumps({'prefix': 'lkbx/pr-1/2-1', 'files': [file]}).encode())


@patch.dict(os.environ, OIDC)
class StorageTests(unittest.TestCase):
    def test_uploads_and_links_with_the_workflow_identity_only(self):
        dashboard = Dashboard('production', 'staging')
        storage = evidence.Storage(opener=dashboard)
        self.assertEqual(storage.origin, evidence.DASHBOARDS['production'])
        with tempfile.TemporaryDirectory() as temp:
            gif = Path(temp) / 'r8.gif'
            gif.write_bytes(b'GIF89a')
            url = storage.publish('r8.gif', gif, 'image/gif')
        self.assertEqual(url, 'https://storage.example/read/r8.gif')
        signed = [r for r in dashboard.requests if r.full_url.endswith(evidence.EVIDENCE_PATH) and r.data != b'{}']
        self.assertEqual([json.loads(r.data) for r in signed],
                         [{'action': 'upload', 'files': ['r8.gif']}, {'action': 'sign', 'files': ['r8.gif']}])
        self.assertTrue(all(r.get_header('Authorization') == 'Bearer oidc:rad-firmware-hil-evidence'
                            for r in signed))
        upload = next(r for r in dashboard.requests if r.full_url.startswith('https://storage.example/upload/'))
        self.assertEqual((upload.get_method(), upload.data, upload.get_header('Content-type')),
                         ('PUT', b'GIF89a', 'image/gif'))
        self.assertFalse(any(r.has_header('Apikey') for r in dashboard.requests))

    def test_uses_staging_until_production_has_the_endpoint(self):
        self.assertEqual(evidence.Storage(opener=Dashboard('staging')).origin, evidence.DASHBOARDS['staging'])

    def test_a_pinned_environment_is_the_only_one_tried(self):
        dashboard = Dashboard('production', 'staging')
        self.assertEqual(evidence.Storage('staging', opener=dashboard).origin, evidence.DASHBOARDS['staging'])
        self.assertFalse(any(evidence.DASHBOARDS['production'] in r.full_url for r in dashboard.requests))
        with self.assertRaisesRegex(RuntimeError, 'no dashboard'):
            evidence.Storage('production', opener=Dashboard('staging'))

    def test_needs_an_oidc_token_permission(self):
        with patch.dict(os.environ, {'ACTIONS_ID_TOKEN_REQUEST_URL': ''}):
            with self.assertRaisesRegex(RuntimeError, 'id-token: write'):
                evidence.Storage(opener=Dashboard('production'))


class RecordingTests(unittest.TestCase):
    def test_only_plain_recorded_files_inside_the_evidence_folder(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            videos = root / 'results' / 'video'
            videos.mkdir(parents=True)
            for name in ('r8.mp4', 'motor-before.jpg', 'notes.txt'):
                (videos / name).write_bytes(b'x')
            (root / 'secret.mp4').write_bytes(b'x')
            self.assertEqual(evidence.recording(videos, 'r8.mp4', ('.mp4',)), videos / 'r8.mp4')
            self.assertEqual(evidence.recording(videos, 'motor-before.jpg', ('.jpg',)), videos / 'motor-before.jpg')
            for name in ('../../secret.mp4', '../secret.mp4', 'notes.txt', 'missing.mp4', '..\\secret.mp4',
                         '/etc/passwd', '', None, 7, 'r8.mp4/'):
                self.assertIsNone(evidence.recording(videos, name, ('.mp4', '.jpg')), name)

    def test_refuses_parent_steps_absolute_paths_and_bad_names(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            videos = root / 'results' / 'video'
            videos.mkdir(parents=True)
            (videos / 'r8.mp4').write_bytes(b'x')
            (root / 'results' / 'results.json').write_bytes(b'{}')
            for name in ('..', '../results.json', '../video/r8.mp4', str(videos / 'r8.mp4'), str(root / 'x.mp4'),
                         '.r8.mp4', '-r8.mp4', 'r8 copy.mp4', 'r8.MP4', 'r8.mp4.sh', 'r8.gif', 'r8;x.mp4',
                         'r8\x00.mp4', 'r8\n.mp4', 'a' * 100 + '.mp4', 'r8.mp4\n'):
                self.assertIsNone(evidence.recording(videos, name, ('.mp4',)), repr(name))
            self.assertIsNone(evidence.recording(None, 'r8.mp4', ('.mp4',)))

    def test_refuses_links_even_to_files_inside_the_folder(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            videos = root / 'results' / 'video'
            videos.mkdir(parents=True)
            (videos / 'r8.mp4').write_bytes(b'x')
            (root / 'outside.mp4').write_bytes(b'x')
            (videos / 'r2.mp4').symlink_to(root / 'outside.mp4')
            (videos / 'copy.mp4').symlink_to(videos / 'r8.mp4')
            (videos / 'loop.mp4').symlink_to(videos / 'loop.mp4')
            (videos / 'folder.mp4').mkdir()
            for name in ('r2.mp4', 'copy.mp4', 'loop.mp4', 'folder.mp4'):
                self.assertIsNone(evidence.recording(videos, name, ('.mp4',)), name)
            self.assertEqual(evidence.recording(videos, 'r8.mp4', ('.mp4',)), videos / 'r8.mp4')

    def test_refuses_empty_and_oversized_files(self):
        with tempfile.TemporaryDirectory() as temp:
            videos = Path(temp)
            (videos / 'empty.mp4').write_bytes(b'')
            (videos / 'large.jpg').write_bytes(b'x' * 11)
            (videos / 'small.jpg').write_bytes(b'x' * 10)
            with patch.dict(evidence.MEDIA_BYTES, {'.jpg': 10}):
                self.assertIsNone(evidence.recording(videos, 'empty.mp4', ('.mp4',)))
                self.assertIsNone(evidence.recording(videos, 'large.jpg', ('.jpg',)))
                self.assertEqual(evidence.recording(videos, 'small.jpg', ('.jpg',)), videos / 'small.jpg')

    def test_the_evidence_folder_is_a_real_folder_inside_the_evidence(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            self.assertIsNone(evidence.evidence_folder(root / 'evidence'))
            evidence_root = root / 'evidence'
            (evidence_root / 'results' / 'video').mkdir(parents=True)
            self.assertEqual(evidence.evidence_folder(evidence_root),
                             (evidence_root / 'results' / 'video').resolve())
            elsewhere = root / 'elsewhere'
            (elsewhere / 'video').mkdir(parents=True)
            linked_video = root / 'linked-video'
            (linked_video / 'results').mkdir(parents=True)
            (linked_video / 'results' / 'video').symlink_to(elsewhere / 'video')
            linked_results = root / 'linked-results'
            linked_results.mkdir()
            (linked_results / 'results').symlink_to(elsewhere)
            for candidate in (linked_video, linked_results):
                self.assertIsNone(evidence.evidence_folder(candidate), candidate.name)


class CommentTests(unittest.TestCase):
    """The public comment names rig units by variant and publishes only evidence-folder media."""

    def run_main(self, root, results, manifest):
        (root / 'results' / 'video').mkdir(parents=True, exist_ok=True)
        (root / 'results' / 'results.json').write_text(json.dumps(results))
        (root / 'results' / 'video' / 'manifest.json').write_text(json.dumps(manifest))
        published, calls = [], []
        self.previews, self.videos = [], []

        class Storage:
            def __init__(self, environment=None):
                pass

            def publish(self, name, file, content_type):
                published.append((name, file))
                return f'https://storage.example/read/{name}'

        def run(command, **kwargs):
            calls.append((command, kwargs))
            return MagicMock(stdout='')

        def preview(video, target, *sizes):
            target.write_bytes(b'GIF89a')
            self.previews.append(sizes)
            return 4.0

        environment = {'GITHUB_REPOSITORY': 'researchanddesire/lkbx', 'GITHUB_RUN_ID': '2',
                       'GITHUB_RUN_ATTEMPT': '1', 'GITHUB_SHA': 'a' * 40}
        argv = ['hil_evidence.py', '--evidence', str(root), '--pr', '1', '--hardware-result', 'success']
        with patch.dict(os.environ, environment), patch.object(sys, 'argv', argv), \
                patch.object(evidence, 'Storage', Storage), patch.object(evidence.subprocess, 'run', run), \
                patch.object(evidence, 'preview', preview), patch.object(evidence, 'duration', lambda _: 60.0), \
                patch.object(evidence, 'web_video', lambda video, target, *quality: (
                    self.videos.append(quality), target.write_bytes(b'mp4'))), \
                patch('builtins.print'):
            self.assertEqual(evidence.main(), 0)
        body = json.loads(next(kwargs['input'] for _, kwargs in calls if 'input' in kwargs))['body']
        return body, published

    def test_names_each_unit_by_its_variant_never_its_device_id(self):
        results = {'devices': [
            {'variant': 'r2', 'device_id': 'AABBCC000001', 'status': 'passed', 'heartbeats': 40},
            {'variant': 'r8', 'device_id': 'AABBCC000002', 'status': 'failed', 'error': 'readiness not reached'},
            {'variant': 'AABBCC000003', 'device_id': 'AABBCC000003', 'status': 'failed'}]}
        manifest = {'product': 'lockbox', 'views': [
            {'variant': 'r2', 'label': 'Lockbox R2 AABBCC000001', 'file': 'r2.mp4'},
            {'variant': 'r8', 'label': 'Lockbox R8 AABBCC000002', 'file': 'r8.mp4'}],
            'events': [{'t': 1, 'variant': 'r2', 'event': 'flashing'},
                       {'t': 2, 'variant': 'AABBCC000001', 'event': 'flashing'}]}
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / 'results' / 'video').mkdir(parents=True)
            for name in ('r2.mp4', 'r8.mp4'):
                (root / 'results' / 'video' / name).write_bytes(b'video')
            body, published = self.run_main(root, results, manifest)
        self.assertNotIn('AABBCC', body)
        for label in ('R2 bench unit', 'R8 bench unit', 'Bench unit'):
            self.assertIn(f'| {label} |', body)
        self.assertEqual(sorted(name for name, _ in published), ['r2.gif', 'r2.mp4', 'r8.gif', 'r8.mp4'])

    def test_publishes_nothing_from_outside_the_evidence_folder(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp) / 'evidence'
            (root / 'results' / 'video').mkdir(parents=True)
            (Path(temp) / 'outside.jpg').write_bytes(b'jpeg')
            (root / 'results' / 'video' / 'linked.jpg').symlink_to(Path(temp) / 'outside.jpg')
            (root / 'results' / 'video' / 'motor-before.jpg').write_bytes(b'jpeg')
            manifest = {'product': 'ossm', 'views': [{'variant': '16mb', 'file': '../../../outside.mp4'}],
                        'context': [{'label': 'Motor', 'file': str(Path(temp) / 'outside.jpg')},
                                    {'label': 'Motor', 'file': '../../../outside.jpg'},
                                    {'label': 'Motor', 'file': 'linked.jpg'},
                                    {'label': 'Motor (before)', 'file': 'motor-before.jpg'}]}
            results = {'devices': [{'variant': '16mb', 'device_id': 'AABBCC000001', 'status': 'passed'}]}
            (root / 'results' / 'rs485-guard.json').write_text('{"preflight": "ready"}')
            body, published = self.run_main(root, results, manifest)
        self.assertEqual([(name, file.name) for name, file in published], [('motor-before.jpg', 'motor-before.jpg')])
        self.assertIn('Skipped the 16MB bench unit video', body)
        self.assertEqual(body.count('Skipped a still'), 3)
        self.assertNotIn('outside', body)


def run_step(key, title, status='passed', started=0.0, ended=1.0, detail='', pace='real', settings=None):
    return dict(key=key, title=title, status=status, started=started, ended=ended, detail=detail, pace=pace,
                settings=settings)


class StepTests(CommentTests):
    """A run that reports its steps says what passed, what failed and where it is in the video."""
    STEPS = [
        run_step('flash', 'Identity check and flash', ended=60.0, pace='fast', detail='every image written and verified'),
        run_step('boot', 'Boot and homing', started=60.0, ended=80.0, detail='ready 19 s after reset; homed'),
        run_step('soak', 'Idle for 3 minutes, online', started=80.0, ended=260.0, pace='fast'),
        run_step('stroke-simple', 'Stroke Engine: Simple Stroke', started=262.0, ended=302.0,
                 settings=dict(pattern='Simple Stroke', depth=60, stroke=30, sensation=50, speed=5),
                 detail='49 mm of travel, between 58 and 107 mm from the home stop'),
        run_step('streaming', 'Streaming', 'failed', started=302.0, ended=326.0,
                 settings=dict(depth=60, stroke=50, sensation=50, speed=20),
                 detail="the guard's encoder saw 2 mm of travel in Streaming; at least 20 mm is required"),
        run_step('stop', 'Stop and return to the menu', 'skipped', started=326.0, ended=326.0, pace='check',
                 detail='not run: an earlier step failed'),
        run_step('memory', 'Internal RAM while a mode runs', started=327.0, ended=327.0, pace='check',
                 detail='lowest over 12 heartbeats: free 25.6 KB (floor 12 KB)'),
        run_step('controller', 'Controller screen shows its pages', 'warning', started=327.0, ended=327.0,
                 pace='check', detail='nothing appeared on the controller screen in 3 photographs of 3 pages'),
    ]
    SEGMENTS = [dict(start=0.0, end=60.0, speed=8.0), dict(start=60.0, end=80.0, speed=1.0),
                dict(start=80.0, end=260.0, speed=8.0), dict(start=260.0, end=330.0, speed=1.0)]

    def evidence(self, root, steps=None, **manifest):
        videos = root / 'results' / 'video'
        videos.mkdir(parents=True)
        for name in ('16mb.mp4', 'controller-00.jpg', 'controller-01.jpg'):
            (videos / name).write_bytes(b'media')
        results = {'devices': [{'variant': '16mb', 'device_id': 'AABBCC000001', 'product': 'ossm', 'status': 'failed',
                                'error': 'Streaming did not move', 'heartbeats': 60,
                                'steps': self.STEPS if steps is None else steps}]}
        manifest = dict(dict(product='ossm', layout='rail', segments=self.SEGMENTS,
                             views=[{'variant': '16mb', 'label': 'OSSM rail with test data', 'file': '16mb.mp4'}],
                             events=[{'t': 70.0, 'video': 17.5, 'variant': '16mb', 'event': 'reset and observe'},
                                     {'t': 262.0, 'video': 52.0, 'variant': 'camera',
                                      'event': 'controller photographed: Main menu'}],
                             controller=dict(label='OSSM remote', required=False,
                                             verdict=dict(shows=False, seen=2, lit=0, changed=0),
                                             photographs=[
                                                 dict(t=2.0, key='before', label='before the run',
                                                      file='controller-00.jpg'),
                                                 dict(t=262.0, key='menu', label='Main menu', file='controller-01.jpg'),
                                                 dict(t=270.0, key='x', label='Elsewhere', file='../../secret.jpg')])),
                        **manifest)
        return results, manifest

    def test_every_step_has_a_row_with_its_result_and_its_place_in_the_video(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            body, published = self.run_main(root, *self.evidence(root))
        self.assertIn('### What the 16MB bench unit did', body)
        self.assertIn('5 of 8 steps passed; failed at **Streaming**; 1 not run; 1 reported without failing the run.',
                      body)
        rows = [line for line in body.splitlines() if re.match(r'\| \d+ \| ', line)]
        self.assertEqual(len(rows), 8)
        self.assertEqual(rows[0], '| 1 | Identity check and flash | ✅ passed | every image written and verified '
                                  '| 0:00 |')
        # Waits play 8x faster in the video: the boot starts 7.5 s in, the first mode 52 s in.
        self.assertEqual(rows[1], '| 2 | Boot and homing | ✅ passed | ready 19 s after reset; homed | 0:07 |')
        self.assertEqual(rows[3], '| 4 | Stroke Engine: Simple Stroke | ✅ passed | sent pattern Simple Stroke, '
                                  'speed 5 %, stroke 30 %, depth 60 %, sensation 50 %; 49 mm of travel, between 58 '
                                  'and 107 mm from the home stop | 0:52 |')
        self.assertIn('| 5 | Streaming | ❌ failed | sent speed 20 %, stroke 50 %, depth 60 %, sensation 50 %; '
                      "the guard's encoder saw 2 mm of travel in Streaming; at least 20 mm is required | 1:32 |", body)
        self.assertIn('| 6 | Stop and return to the menu | ⏭️ not run | not run: an earlier step failed | — |', body)
        self.assertIn('| 8 | Controller screen shows its pages | ⚠️ reported |', body)
        self.assertNotIn('AABBCC', body)

    def test_the_video_with_test_data_is_published_larger_and_described(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            body, published = self.run_main(root, *self.evidence(root))
        self.assertEqual(self.previews, [(evidence.RAIL_PREVIEW_SECONDS, evidence.RAIL_PREVIEW_SIZES)])
        self.assertEqual(self.videos, [(720, 27)])
        self.assertIn("the rail camera with the run's test data beside it", body)
        self.assertIn('[video](https://storage.example/read/16mb.mp4)', body)
        # The timeline is in the finished video's time.
        self.assertIn('| 18 s | 16mb | reset and observe |', body)
        self.assertIn('| 52 s | camera | controller photographed: Main menu |', body)

    def test_the_controller_photographs_are_shown_with_what_the_run_found(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            body, published = self.run_main(root, *self.evidence(root))
        self.assertEqual(sorted(name for name, _ in published),
                         ['16mb.gif', '16mb.mp4', 'controller-00.jpg', 'controller-01.jpg'])
        section = body.split('### Controller screen', 1)[1].split('<details>', 1)[0]
        self.assertIn('⚠️ nothing appeared on the controller screen in 3 photographs of 3 pages', section)
        self.assertIn('<img src="https://storage.example/read/controller-01.jpg" width="200" alt="Main menu (0:52)"',
                      section)
        self.assertIn('Photographed while the carriage rested: before the run (0:00), Main menu (0:52).', section)
        self.assertEqual(body.count('Skipped a controller photograph'), 1)
        self.assertNotIn('secret', body)

    def test_text_from_the_rig_cannot_break_the_table_or_notify_anyone(self):
        steps = [run_step('boot', 'Boot | and <b>homing</b>', 'failed',
                          detail='state `x` | <img src=x onerror=1> @AJ-Koenig [link](https://example.test) **bold**\n'
                                 'second line', settings=dict(pattern='A|B', speed='<5>')),
                 dict(title='no status'), 'not a step', dict(key='x', title='Bad status', status='exploded')]
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            body, _ = self.run_main(root, *self.evidence(root, steps))
        rows = [line for line in body.splitlines() if re.match(r'\| \d+ \| ', line)]
        self.assertEqual(len(rows), 1)
        row = rows[0]
        self.assertEqual(len(re.findall(r'(?<!\\)\|', row)), 6)       # five cells: no extra column
        for raw in ('<b>', '<img', '@AJ-Koenig', '`', '](https://', '**bold**', '\n'):
            self.assertNotIn(raw, row)
        self.assertIn('Boot \\| and &lt;b&gt;homing&lt;/b&gt;', row)
        self.assertIn('second line', row)

    def test_a_run_without_steps_or_layout_reads_as_it_always_did(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            results, manifest = self.evidence(root, [], layout=None, controller=None, segments=None, events=[
                {'t': 70.0, 'variant': '16mb', 'event': 'reset and observe'}])
            del results['devices'][0]['steps']
            body, published = self.run_main(root, results, manifest)
        self.assertNotIn('### What the', body)
        self.assertNotIn('### Controller screen', body)
        self.assertEqual(self.previews, [()])
        self.assertEqual(self.videos, [()])
        self.assertIn('whole run at 4× speed; the clock in the corner', body)
        self.assertIn('| 70 s | 16mb | reset and observe |', body)

    def test_helpers(self):
        self.assertEqual(evidence.video_time(70.0, self.SEGMENTS), 17.5)
        self.assertEqual(evidence.video_time(262.0, self.SEGMENTS), 52.0)
        self.assertEqual(evidence.video_time(9999, self.SEGMENTS), 120.0)
        self.assertEqual(evidence.video_time(12.5, None), 12.5)
        self.assertIsNone(evidence.video_time('soon', self.SEGMENTS))
        self.assertIsNone(evidence.video_time(5, [dict(start=0, end=10, speed=0)]))
        self.assertIsNone(evidence.video_time(5, ['broken']))
        self.assertEqual([evidence.clock(value) for value in (0, 59.9, 60, 754.2, None, -1, True)],
                         ['0:00', '0:59', '1:00', '12:34', '—', '—', '—'])
        self.assertEqual(evidence.cell('a' * 400, 10), 'a' * 9 + '…')


class WorkflowTests(unittest.TestCase):
    def test_no_workflow_reads_the_organization_supabase_token(self):
        for workflow in sorted(WORKFLOWS.glob('*.y*ml')):
            text = workflow.read_text(encoding='utf-8')
            self.assertNotRegex(text, r'secrets\.SUPABASE_', f'{workflow.name} reads a Supabase secret')

    def test_the_alias_key_is_read_only_inside_a_protected_environment(self):
        for workflow in sorted(WORKFLOWS.glob('*.y*ml')):
            jobs = re.split(r'(?m)^  (?=[\w-]+:\n)', workflow.read_text(encoding='utf-8').split('\njobs:\n', 1)[-1])
            for job in jobs:
                if 'FIRMWARE_ALIAS_SUPABASE_TOKEN' in job:
                    self.assertRegex(job, r'(?m)^    environment: firmware-(staging|production)$', workflow.name)

    def test_the_evidence_job_proves_its_identity_with_oidc(self):
        text = (WORKFLOWS / 'pr-firmware.yml').read_text(encoding='utf-8')
        job = re.search(r'^  hardware_evidence:\n(.*?)(?=^  \S|\Z)', text, re.M | re.S).group(1)
        self.assertRegex(job, r'(?m)^      id-token: write$')
        self.assertNotIn('secrets.', job)


if __name__ == '__main__':
    unittest.main()
