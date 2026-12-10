"""Hardware evidence reaches storage through the dashboard, never a Supabase credential."""
import io
import json
import os
from pathlib import Path
import re
import tempfile
import unittest
from unittest.mock import patch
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
