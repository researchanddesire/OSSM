"""What a run publishes names no board, no bench network and no camera."""
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run  # noqa: E402
from catalog import policy  # noqa: E402
from public import public, public_error, public_record, public_result  # noqa: E402
from video import Recorder  # noqa: E402

MAC = 'AABBCC000001'
SPEC = policy('researchanddesire/dtt', 'v1')
ESPTOOL = 'Chip is ESP32-S3 (revision v0.2)\nMAC: aa:bb:cc:00:00:01\nDetected flash size: 4MB\n'


class PublicTextTests(unittest.TestCase):
    def test_hardware_addresses_are_left_out(self):
        for address in ('aa:bb:cc:00:00:01', 'AA:BB:CC:00:00:01', 'aa-bb-cc-00-00-01'):
            self.assertEqual(public(f'MAC: {address}.\n"{address}"'), 'MAC: [address].\n"[address]"')

    def test_local_addresses_become_the_one_the_firmwares_report(self):
        self.assertEqual(public('{"ip":"10.0.0.4"} http://192.168.1.10:8765/ at 172.16.0.9.'),
                         '{"ip":"192.0.2.1"} http://192.0.2.1:8765/ at 192.0.2.1.')

    def test_the_rest_of_a_line_stays_as_it_is(self):
        for text in ('0.0.0.0', '127.0.0.1', '169.254.3.4', '192.0.2.1', '300.1.1.1', '1.2.3.4.5',
                     'esptool.py v4.11.0', 'Windows 10.0.19045.3803', '08:01:12', 'a1b2c3' * 10,
                     'Wrote 1441792 bytes at 0x00010000 in 12.5 seconds', 'mqtts://broker.example.com'):
            self.assertEqual(public(text), text)

    def test_an_error_names_the_program_and_not_its_command_line(self):
        camera = ['C:\\rad-hil\\ffmpeg.exe', '-i', 'video=camera-path']
        self.assertEqual(public_error(subprocess.CalledProcessError(1, camera)), 'ffmpeg.exe ended with code 1')
        port = [sys.executable, '-m', 'esptool', '--port', 'COM99', 'read_mac']
        self.assertEqual(public_error(subprocess.TimeoutExpired(port, 90)), 'esptool did not finish within 90 s')
        self.assertEqual(public_error(RuntimeError('no answer from 10.0.0.4')), 'no answer from 192.0.2.1')

    def test_records_and_results_keep_everything_but_the_identity(self):
        record = dict(event='boot', variant='r8', device_id=MAC, factory_id='1234-5678-9ABC')
        self.assertEqual(public_record(record), dict(record, device_id='[address]', factory_id='[id]'))
        self.assertEqual(public_record(dict(factory_id='none', ready=True)), dict(factory_id='none', ready=True))
        self.assertEqual(record['device_id'], MAC)
        result = dict(variant='16mb', status='passed', device_id=MAC, play=dict(address='AA:BB:CC:00:00:03', moves=[1]))
        self.assertEqual(public_result(result), dict(variant='16mb', status='passed', play=dict(moves=[1])))
        self.assertIn('address', result['play'])


class PublishedEvidenceTests(unittest.TestCase):
    def test_esptool_output_is_filtered_in_the_log_only(self):
        log = io.StringIO()
        with patch('run.subprocess.run', return_value=subprocess.CompletedProcess([], 0, ESPTOOL)):
            output = run.esptool('COM99', SPEC, ['read_mac'], log)
        self.assertEqual(run.answered_mac(output), MAC)
        self.assertEqual(log.getvalue(), ESPTOOL.replace('aa:bb:cc:00:00:01', '[address]'))

    def flash(self, **behaviour):
        log = io.StringIO()
        with patch('run.subprocess.run', **behaviour):
            try:
                run.flash('COM99', SPEC, dict(device_id=MAC, flash_bytes=4194304), Path('bundle'), log)
                error = None
            except RuntimeError as failure:
                error = str(failure)
        return error, log.getvalue()

    def test_the_flash_log_is_filtered_however_the_write_ends(self):
        output = ESPTOOL.replace('\n', '\r\n').encode()
        kept = ESPTOOL.replace('aa:bb:cc:00:00:01', '[address]')
        self.assertEqual(self.flash(return_value=subprocess.CompletedProcess([], 0, output)), (None, kept))
        self.assertEqual(self.flash(return_value=subprocess.CompletedProcess([], 2, output)),
                         ('verified flash failed; no retry is permitted', kept))
        for partial, text in ((output, kept), (None, '')):
            self.assertEqual(self.flash(side_effect=subprocess.TimeoutExpired('write.py', 240, partial)),
                             ('flashing timed out; no retry is permitted', text))

    def test_a_device_result_names_the_variant_only(self):
        manifest = dict(repository='researchanddesire/dtt', product='dtt', build_sha='a' * 40,
                        variants=dict(v1=dict(image_sha256='b' * 64)))
        hung = subprocess.TimeoutExpired([sys.executable, '-m', 'esptool', '--port', 'COM99'], 90)
        with tempfile.TemporaryDirectory() as directory, patch('run.find_port', return_value='COM99'), \
             patch('run.probe', side_effect=hung):
            result = run.test_device('v1', dict(device_id=MAC, flash_bytes=4194304), manifest, Path('bundle'),
                                     Path(directory))
            written = Path(directory, 'v1-result.json').read_text()
        self.assertEqual(result['error'], 'esptool did not finish within 90 s')
        self.assertNotIn('device_id', result)
        for private in (MAC, 'COM99'):
            self.assertNotIn(private, written)

    def test_the_recording_names_its_camera_by_number(self):
        device = '@device_pnp_example'
        with tempfile.TemporaryDirectory() as root:
            ffmpeg = Path(root, 'ffmpeg.exe')
            ffmpeg.write_bytes(b'')
            config = dict(schema=1, ffmpeg=str(ffmpeg), cameras={'2': dict(device=device, serial='EXAMPLE-SERIAL')},
                          products=dict(dtt=dict(camera='2', views=dict(v1=dict(crop=[0, 0, 1, 1])))))
            Path(root, 'cameras.json').write_text(json.dumps(config))
            recorder = Recorder(Path(root, 'cameras.json'), 'dtt', ['v1'], root)

            def started(command, stderr, **_):
                stderr.write(f'[dshow] video={device}: I/O error\n'.encode())
                return unittest.mock.MagicMock(poll=lambda: None)
            with patch('video.camera_service_up', return_value=False), patch('video.time.sleep'), \
                 patch('video.subprocess.Popen', side_effect=started), \
                 patch('video.subprocess.run', side_effect=subprocess.CalledProcessError(1, [str(ffmpeg), device])):
                recorder.start()
                recorder.stop()
            manifest = Path(root, 'video', 'manifest.json').read_text()
            self.assertEqual(json.loads(manifest)['camera'], dict(id='2'))
            self.assertIn('ffmpeg.exe ended with code 1', json.loads(manifest)['error'])
            self.assertEqual(Path(root, 'video', 'ffmpeg.log').read_text(), '[dshow] video=camera 2: I/O error\n')
            for private in (device, 'EXAMPLE-SERIAL'):
                self.assertNotIn(private, manifest)


if __name__ == '__main__':
    unittest.main()
