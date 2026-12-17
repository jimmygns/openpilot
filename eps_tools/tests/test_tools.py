import contextlib
import importlib.util
import io
from pathlib import Path
import runpy
import struct
import subprocess
import sys
import tempfile
import types
import unittest
from unittest.mock import MagicMock, Mock, patch

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))
import check_rwd  # noqa: E402
from rwd_format.x5a import x5a  # noqa: E402


def load(name, filename):
    spec = importlib.util.spec_from_file_location(name, TOOLS / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Negative(Exception):
    pass


class Timeout(Exception):
    pass


def dependencies():
    uds = types.ModuleType('opendbc.car.uds')
    uds.UdsClient = Mock()
    uds.NegativeResponseError = Negative
    uds.MessageTimeoutError = Timeout
    for name in ('SESSION_TYPE', 'ACCESS_TYPE', 'ROUTINE_CONTROL_TYPE', 'ROUTINE_IDENTIFIER_TYPE',
                 'DATA_IDENTIFIER_TYPE', 'RESET_TYPE'):
        setattr(uds, name, types.SimpleNamespace(**{key: i for i, key in enumerate((
            'DEFAULT', 'EXTENDED_DIAGNOSTIC', 'PROGRAMMING', 'APPLICATION_SOFTWARE_IDENTIFICATION',
            'VIN', 'REQUEST_SEED', 'SEND_KEY', 'START', 'ERASE_MEMORY', 'CHECK_PROGRAMMING_DEPENDENCIES', 'HARD'))}))
    panda = types.ModuleType('panda')
    panda.Panda = Mock()
    structs = types.ModuleType('opendbc.car.structs')
    structs.CarParams = types.SimpleNamespace(SafetyModel=types.SimpleNamespace(elm327=1))
    return {'panda': panda, 'opendbc': types.ModuleType('opendbc'),
            'opendbc.car': types.ModuleType('opendbc.car'), 'opendbc.car.uds': uds,
            'opendbc.car.structs': structs, 'tqdm': types.SimpleNamespace(tqdm=Mock())}


def image(length=0x4c000, key=b'\x01\x02\x03', ids=1, secrets=1):
    inverse = {v: k for k, v in check_rwd.DECRYPT_LOOKUP.items()}
    payload = bytes([inverse[0]]) * length
    # Six headers: target ECU, matching software ID, seed secret, encryption key.
    header = (b'\x00\x00\x01\x01\x30' + bytes([ids]) + b'\x01A' * ids +
              bytes([secrets]) + (b'\x06' + b'\x00' * 6) * secrets + b'\x01\x03' + key)
    body = b'\x5a\x0d\x0a' + header + struct.pack('!II', 0x10000, length) + payload
    return body + struct.pack('<I', sum(body) & 0xffffffff)


def rom_crc_image(software_id=b'39990-TJB,A220', start=0xc000, length=0x74000, stale=False, edits=()):
    """A THR/TJB-shaped image whose checksums are right and ROM CRCs right unless stale; edits = (flash addr, bytes)."""
    app = bytearray(length)
    for addr, data in edits:
        app[addr - start:addr - start + len(data)] = data
    for region_start, region_end, slot in check_rwd.ROM_CRC_REGIONS:
        app[region_start - start + 7] = 0x5a  # some content to CRC
        crc = check_rwd.crc32_bzip2(app[region_start - start:region_end - start])
        app[slot - start:slot - start + 4] = struct.pack('!I', crc ^ (1 if stale else 0))
    for func, offset, _label in check_rwd.checksum_definitions(length):
        words = struct.unpack(f'!{offset // 2}H', app[:offset])
        app[offset:offset + 2] = struct.pack('!H', (sum(words) * (-1 if func else 1)) & 0xffff)
    inverse = {v: k for k, v in check_rwd.DECRYPT_LOOKUP.items()}
    header = (b'\x00\x00\x01\x01\x30\x01' + bytes([len(software_id)]) + software_id +
              b'\x01\x06' + b'\x00' * 6 + b'\x01\x03\x01\x02\x03')
    body = b'\x5a\x0d\x0a' + header + struct.pack('!II', start, length) + bytes(inverse[b] for b in app)
    return body + struct.pack('<I', sum(body) & 0xffffffff)


def t6z_image(software_ids=(b'39990-T6Z-A110', b'39990,T6Z,A110', b'39990-T6Z,A110'), corrupt=False, start=0x10000,
              product=b'HNAB11FMM022518A', part=b'39990-T6Z,A110'):
    """A V850-shaped image: product block + part number in the app, each bank LE32-summing to 0 via its last word."""
    length, keys = check_rwd.T6Z_LENGTH, b'\x01\x02\x03'
    app = bytearray(b'\xff' * length)
    app[0x3428:0x3438] = product
    app[0x3438:0x3446] = part
    for win_start, win_end in check_rwd.T6Z_SUM_WINDOWS:
        hole = win_end - 4
        app[hole:hole + 4] = b'\x00' * 4
        app[hole:hole + 4] = struct.pack('<I', (-check_rwd.le32_sum(app, win_start, win_end)) & 0xffffffff)
    if corrupt:
        app[0x20000] ^= 1
    k0, k1, k2 = keys
    encrypted = bytes(((((p - k0) & 0xff) ^ k1) + k2) & 0xff for p in app)
    ids = b''.join(bytes([len(i)]) + i for i in software_ids)
    header = (b'\x00\x00\x01\x01\x30' + bytes([len(software_ids)]) + ids +
              b'\x02' + (b'\x06' + b'\x00\x11\x00\x12\x10\x20') * 2 + b'\x01\x03' + keys)
    body = b'\x5a\x0d\x0a' + header + struct.pack('!II', start, length) + encrypted
    return body + struct.pack('<I', sum(body) & 0xffffffff)


class ValidationTests(unittest.TestCase):
    def test_parser_rejects_malformed(self):
        good = image()
        for raw in (b'', b'\x5a', good[:12], good[:-6], good[:-1], good + b'x', b'\x31' + good[1:]):
            with self.subTest(length=len(raw)), self.assertRaises(ValueError):
                x5a(raw)

    def test_checker_and_cli(self):
        with tempfile.TemporaryDirectory(dir=TOOLS / 'tests') as folder:
            good = Path(folder) / 'good.rwd'
            bad = Path(folder) / 'bad.rwd'
            unknown = Path(folder) / 'unknown.rwd'
            good.write_bytes(image())
            raw = bytearray(image())
            raw[-5] ^= 1
            raw[-4:] = struct.pack('<I', sum(raw[:-4]))
            bad.write_bytes(raw)
            unknown.write_bytes(image(8))
            with contextlib.redirect_stdout(io.StringIO()) as output:
                self.assertTrue(check_rwd.check(good))
                self.assertFalse(check_rwd.check(bad))
                self.assertFalse(check_rwd.check(unknown))
            self.assertIn('too short', output.getvalue())
            for optimized in (False, True):
                bad.write_bytes(raw)
                command = [sys.executable] + (['-O'] if optimized else []) + [str(TOOLS / 'check_rwd.py')]
                self.assertEqual(subprocess.run(command + [str(good)], capture_output=True).returncode, 0)
                self.assertNotEqual(subprocess.run(command + [str(good), str(bad)], capture_output=True).returncode, 0)
                self.assertNotEqual(subprocess.run(command + [str(unknown)], capture_output=True).returncode, 0)
                bad.write_bytes(b'')
                self.assertNotEqual(subprocess.run(command + [str(bad)], capture_output=True).returncode, 0)

    def test_every_image_gets_the_standard_checks(self):
        raw = bytearray(image())
        raw[-5] ^= 1
        raw[-4:] = struct.pack('<I', sum(raw[:-4]))
        # Lengths and keys outside the TLA/Clarity images are still validated, not skipped.
        cases = ((image(), True), (image(0x1000), True), (image(key=b'xyz'), True),
                 (image(8), False), (image(0x1001), False), (bytes(raw), False),
                 (image(secrets=2), False), (image(ids=0, secrets=0), False), (b'', False))
        with tempfile.TemporaryDirectory(dir=TOOLS / 'tests') as folder:
            path = Path(folder) / 'image.rwd'
            for raw, expected in cases:
                path.write_bytes(raw)
                with self.subTest(length=len(raw), expected=expected), contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(check_rwd.check(path), expected)

    def test_t6z_images_get_their_own_checks(self):
        # Ridgeline T6Z-A110: its own cipher and LE32 bank sums, 3 software IDs against 2 seed secrets.
        cases = ((t6z_image(), True), (t6z_image(corrupt=True), False), (t6z_image(start=0xc000), False),
                 # angle builds ('+' in the header IDs and the app part number) and the Pilot TG7 (same family)
                 (t6z_image(software_ids=(b'39990-T6Z-A110', b'39990+T6Z+A110'), part=b'39990+T6Z+A110'), True),
                 (t6z_image(software_ids=(b'39990-TG7-A070', b'39990+TG7+A070'), product=b'HN9A10BMM019518A',
                            part=b'39990+TG7+A070'), True),
                 # not a V850 app: no HN product block, or another ECU's part number
                 (t6z_image(product=b'XXAB11FMM022518A'), False), (t6z_image(part=b'39990-TJB-A220'), False))
        with tempfile.TemporaryDirectory(dir=TOOLS / 'tests') as folder:
            path = Path(folder) / 't6z.rwd'
            for raw, expected in cases:
                path.write_bytes(raw)
                with self.subTest(expected=expected), contextlib.redirect_stdout(io.StringIO()) as output:
                    self.assertEqual(check_rwd.check(path), expected)
                if expected:
                    self.assertIn('T6Z validate (FF01) sum', output.getvalue())
        # The 3/4 count exception is T6Z's only; other images still need one secret per ID.
        with tempfile.TemporaryDirectory(dir=TOOLS / 'tests') as folder:
            path = Path(folder) / 'image.rwd'
            path.write_bytes(image(ids=3, secrets=2))
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertFalse(check_rwd.check(path))

    def _v850_client(self, drop_seq=None):
        """A fake UDS client for a V850 image: the loader replies 74 20 02 02 (514), and one 36 can go unanswered once."""
        client = Mock()
        client.read_data_by_identifier.return_value = b'39990-T6Z-A110\x00\x00'
        client.security_access.return_value = b'\x00\x01'
        client.request_download.return_value = 514
        dropped = []

        def transfer(seq, data):
            if seq == drop_seq and not dropped:
                dropped.append(seq)
                raise Timeout()
            return b''
        client.transfer_data.side_effect = transfer
        can_client = types.SimpleNamespace(send=Mock())
        names = ('read_data_by_identifier', 'security_access', 'tester_present', 'diagnostic_session_control',
                 'routine_control', 'write_data_by_identifier', 'request_download', 'transfer_data',
                 'request_transfer_exit', 'ecu_reset')
        fake = types.SimpleNamespace(_can_client=can_client, **{name: getattr(client, name) for name in names})
        return client, fake, can_client

    def _run_eps_update(self, fake, *flags):
        modules = dependencies()
        modules['opendbc.car.uds'].UdsClient.return_value = fake
        modules['tqdm'] = types.SimpleNamespace(tqdm=MagicMock())   # the progress bar is a context manager
        with tempfile.TemporaryDirectory(dir=TOOLS / 'tests') as folder:
            path = Path(folder) / 't6z.rwd'
            path.write_bytes(t6z_image())
            with patch.dict(sys.modules, modules), \
                 patch.object(sys, 'argv', ['eps-update.py', str(path), *flags]), \
                 patch('time.sleep'), contextlib.redirect_stdout(io.StringIO()) as output:
                try:
                    runpy.run_path(str(TOOLS / 'eps-update.py'), run_name='__main__')
                    code = None
                except SystemExit as status:
                    code = status.code
        return modules, output.getvalue(), code

    def test_seed_delay_keeps_the_session_alive(self):
        # the extended session drops after ~5 s idle (S3), so the 10 s seed retry wait sends tester present every 2 s
        modules = dependencies()

        class Pending(Exception):
            error_code = 0x37
        modules['opendbc.car.uds'].NegativeResponseError = Pending
        with patch.dict(sys.modules, modules):
            update = load('eps_update_seed', 'eps-update.py')
        client = Mock()
        client.security_access.side_effect = [Pending(), b'\x12\x34']
        with patch('time.sleep') as sleep, contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(update.request_seed(client, 120.0), b'\x12\x34')
        self.assertEqual(client.tester_present.call_count, 4)
        self.assertEqual([c.args[0] for c in sleep.call_args_list], [2.0] * 5)

    def test_v850_images_are_programmed(self):
        # the V850 bootloader takes the same sequence (lab/pilot-tg7/V850_FLASH_PROTOCOL_20261124.md)
        check_rwd.require_uds_flashable(x5a(t6z_image()))
        client, fake, can_client = self._v850_client(drop_seq=5)
        raw_send = can_client.send                                   # eps-update wraps it in place
        modules, output, code = self._run_eps_update(fake, '--danger')
        uds = modules['opendbc.car.uds']
        self.assertIn(code, (None, 0), output)
        self.assertEqual([c.args[1] for c in client.routine_control.call_args_list],
                         [uds.ROUTINE_IDENTIFIER_TYPE.ERASE_MEMORY, uds.ROUTINE_IDENTIFIER_TYPE.CHECK_PROGRAMMING_DEPENDENCIES])
        client.write_data_by_identifier.assert_called_once_with(0xF101, b'\x01\x02\x03')
        client.request_download.assert_called_once_with(0x10000, 0x50000)
        seqs = [c.args[0] for c in client.transfer_data.call_args_list]
        self.assertEqual(len(seqs), 640 + 1)                       # 640 blocks of 512 bytes, block 5 resent once
        self.assertEqual(seqs[4:6], [5, 5])
        self.assertEqual({len(c.args[1]) for c in client.transfer_data.call_args_list}, {512})
        self.assertEqual(seqs[-1], 640 & 0xFF)
        client.request_transfer_exit.assert_called_once()
        client.ecu_reset.assert_called_once()
        self.assertIn('resending', output)
        # consecutive frames are spaced at least 1 ms apart, whatever STmin the ECU asks for; single frames untouched
        fake._can_client.send([b'a', b'b'], delay=0)
        fake._can_client.send([b'a'], delay=0)
        self.assertEqual(raw_send.call_args_list[-2].kwargs['delay'], 0.001)
        self.assertEqual(raw_send.call_args_list[-1].kwargs['delay'], 0)

    def test_v850_transfer_gives_up_after_the_retries(self):
        client, fake, _ = self._v850_client()
        client.transfer_data.side_effect = Timeout()
        _, output, code = self._run_eps_update(fake, '--danger')
        self.assertEqual(code, 1)
        self.assertEqual(client.transfer_data.call_count, 4)    # the first try and 3 resends of block 1
        client.ecu_reset.assert_not_called()

    def test_v850_dry_run_leaves_the_loader_by_reset(self):
        # after 10 02 the V850 RAM loader refuses 10 01; nothing was erased, so 11 01 restarts the app
        client, fake, _ = self._v850_client()
        modules, output, code = self._run_eps_update(fake)
        uds = modules['opendbc.car.uds']
        self.assertEqual(code, 0, output)
        self.assertIn(load('eps_flash_marker', 'flash.py').DRY_RUN_OK_MARKER, output)
        client.ecu_reset.assert_called_once()
        client.routine_control.assert_not_called()
        client.transfer_data.assert_not_called()
        self.assertNotIn(((uds.SESSION_TYPE.DEFAULT,), {}), client.diagnostic_session_control.call_args_list)

    def test_thr_tjb_rom_crcs(self):
        # Odyssey THR and RDX TJB images must also carry valid runtime ROM CRCs;
        # other software IDs are not held to them.
        cases = ((rom_crc_image(), True), (rom_crc_image(b'39990-THR-A020'), True),
                 (rom_crc_image(stale=True), False), (rom_crc_image(b'39990-THR,A020', stale=True), False),
                 (rom_crc_image(start=0x4000), False), (rom_crc_image(b'39990-TLA-A040', stale=True), True))
        with tempfile.TemporaryDirectory(dir=TOOLS / 'tests') as folder:
            path = Path(folder) / 'image.rwd'
            for raw, expected in cases:
                path.write_bytes(raw)
                with self.subTest(expected=expected), contextlib.redirect_stdout(io.StringIO()) as output:
                    self.assertEqual(check_rwd.check(path), expected)
                if not expected:
                    self.assertTrue('ROM CRC failed' in output.getvalue() or 'THR/TJB image' in output.getvalue())

    def test_thr_tjb_monitor_shadows(self):
        # A primary calibration edit must be mirrored to the monitor shadow (TJB's sits 0x4D00 below THR's),
        # in every populated row; checksums and ROM CRCs are recomputed here, so only the shadow check can catch it.
        tracker = struct.pack('!H', 1641)
        cases = (
            (b'39990-THR,A020', ((0x57bd2, tracker), (0x67be8, tracker)), True),
            (b'39990-THR,A020', ((0x57bd2, tracker),), False),
            (b'39990-THR,A020', ((0x57bd2 + 6 * 0x300, tracker),), False),
            (b'39990-TJB,A220', ((0x57bd2, tracker), (0x67be8 - 0x4d00, tracker)), True),
            (b'39990-TJB,A220', ((0x57bd2, tracker), (0x67be8, tracker)), False),
            (b'39990-TJB,A220', ((0x57bd2 + 5 * 0x300, tracker),), True),  # TJB rows 5-6 are erased in the primary only
            (b'39990-TLA,A040', ((0x57bd2, tracker),), True),  # no monitor shadow outside THR/TJB
        )
        with tempfile.TemporaryDirectory(dir=TOOLS / 'tests') as folder:
            path = Path(folder) / 'image.rwd'
            for software_id, edits, expected in cases:
                path.write_bytes(rom_crc_image(software_id, edits=edits))
                with self.subTest(software_id=software_id, edits=edits), contextlib.redirect_stdout(io.StringIO()) as output:
                    self.assertEqual(check_rwd.check(path), expected)
                if not expected:
                    self.assertIn('monitor shadow stale: tracker_1', output.getvalue())

    def test_known_lengths_match_published_offsets(self):
        # Offsets the per-vehicle tables used before validation was generalized, including
        # the RDX TJB entry carried in the Honda PTM openpilot copy.
        known = {0x4c000: (0x4bf80, 0x4bffe), 0x6c000: (0x6bf80, 0x6bffe), 0x74000: (0x73f80, 0x73ffe)}
        for length, (sum_offset, negative_offset) in known.items():
            with self.subTest(length=hex(length)):
                self.assertEqual(check_rwd.checksum_definitions(length),
                                 [(0, sum_offset, "sum"), (1, negative_offset, "negative-sum")])
                with tempfile.TemporaryDirectory(dir=TOOLS / 'tests') as folder:
                    path = Path(folder) / 'image.rwd'
                    path.write_bytes(image(length))
                    with contextlib.redirect_stdout(io.StringIO()):
                        self.assertTrue(check_rwd.check(path))

    def test_x31_bytes_and_validation(self):
        from rwd_format.x31 import x31
        headers = b''
        for identity in (ord('!'), ord('"'), ord('#'), ord('$'), ord('%'), ord('&')):
            delimiter = bytes([identity]) + b'\r\n'
            value = b'010203\r\n' if identity == ord('&') else b''
            headers += delimiter + value + delimiter
        body = b'1\r\n' + headers + b'\x00\x00' + bytes(128)
        raw = body + struct.pack('<I', sum(body))
        self.assertEqual(x31(raw).firmware_blocks, [{"start": 0, "length": 128}])
        for invalid in (b'', raw[:-5], raw[:-4] + bytes(4)):
            with self.assertRaises(ValueError):
                x31(invalid)

    def test_manual_flashing_blocks_unknown_and_malformed(self):
        for raw, flags in ((image(8), []), (b'', []), (image(secrets=2), [])):
            modules = dependencies()
            with tempfile.TemporaryDirectory(dir=TOOLS / 'tests') as folder:
                path = Path(folder) / 'image.rwd'
                path.write_bytes(raw)
                with patch.dict(sys.modules, modules), \
                     patch.object(sys, 'argv', ['eps-update.py', str(path), '--danger', *flags]), \
                     contextlib.redirect_stdout(io.StringIO()), self.assertRaises(SystemExit) as status:
                    runpy.run_path(str(TOOLS / 'eps-update.py'), run_name='__main__')
                self.assertIn('Image validation failed', str(status.exception))
                modules['panda'].Panda.assert_not_called()

    def test_optimized_parser_checksum_and_length(self):
        with tempfile.TemporaryDirectory(dir=TOOLS / 'tests') as folder:
            path = Path(folder) / 'bad.rwd'
            command = [sys.executable, '-O', '-c',
                       'from rwd_format.x5a import x5a; import sys; x5a(open(sys.argv[1], "rb").read())', str(path)]
            for raw in (image()[:-4] + b'\x00' * 4, image() + b'x'):
                path.write_bytes(raw)
                self.assertNotEqual(subprocess.run(command, cwd=TOOLS, capture_output=True).returncode, 0)


class DiagnosticTests(unittest.TestCase):
    def setUp(self):
        self.deps = patch.dict(sys.modules, dependencies())
        self.deps.start()
        self.addCleanup(self.deps.stop)
        self.diag = load('eps_diag_test', 'eps-diag.py')
        self.panda = Mock()
        self.client = Mock()
        self.client.read_data_by_identifier.return_value = b'LIVE'

    def run_diag(self, args=(), sniff=False):
        with patch.object(self.diag, 'connect_panda', return_value=self.panda), \
             patch.object(self.diag, 'UdsClient', return_value=self.client), \
             patch.object(self.diag, 'passive_sniff', return_value={0: sniff}), \
             patch.object(self.diag, 'car_eps_fw_from_params', return_value='CACHED'), \
             contextlib.redirect_stdout(io.StringIO()) as output:
            code = self.diag.main(['-b', '0', *args])
        return code, output.getvalue()

    def test_healthy_is_not_recovery(self):
        code, output = self.run_diag()
        self.assertEqual(code, 0)
        self.assertIn('EPS communication confirmed', output)
        self.assertIn('read live: LIVE', output)
        self.assertNotIn('try the flash again', output)
        self.assertNotIn('Recovery troubleshooting', output)
        self.client.diagnostic_session_control.assert_called_with(self.diag.SESSION_TYPE.DEFAULT)
        self.panda.close.assert_called_once()

    def test_negative_response_and_missing_id(self):
        self.client.tester_present.side_effect = Negative('unsupported')
        self.client.diagnostic_session_control.side_effect = Negative('unsupported')
        self.client.read_data_by_identifier.side_effect = Negative('unsupported')
        code, output = self.run_diag()
        self.assertEqual(code, 0)
        self.assertIn('software ID read=False', output)
        self.assertIn('Cached CarParams', output)
        self.assertIn('default session accepted=False', output)
        self.assertNotIn('stuck', output)
        self.panda.close.assert_called_once()

    def test_timeout_and_passive_only(self):
        self.client.tester_present.side_effect = Timeout()
        self.client.diagnostic_session_control.side_effect = Timeout()
        self.client.read_data_by_identifier.side_effect = Timeout()
        code, output = self.run_diag()
        self.assertEqual(code, 1)
        self.assertIn('not confirmed', output)
        self.assertNotIn('bricked', output)
        self.assertNotIn('Cleanup:', output)
        self.assertEqual(self.client.diagnostic_session_control.call_count, 2)  # default + extended, no cleanup
        self.assertEqual(self.run_diag(['--sniff-only'])[0], 1)
        self.assertEqual(self.run_diag(['--sniff-only'], sniff=True)[0], 0)

    def test_session_acceptance_is_not_id_success(self):
        self.client.tester_present.side_effect = Timeout()
        self.client.read_data_by_identifier.side_effect = Negative('ID unsupported')
        code, output = self.run_diag()
        self.assertEqual(code, 0)
        self.assertIn('default session accepted=True', output)
        self.assertIn('software ID read=False', output)
        self.assertIn('Cached CarParams', output)

    def test_scan_without_responses(self):
        self.client.tester_present.side_effect = Timeout()
        self.assertEqual(self.run_diag(['--scan'])[0], 1)
        self.panda.close.assert_called_once()

    def test_recovery_is_explicit(self):
        code, output = self.run_diag(['--recovery'])
        self.assertEqual(code, 0)
        self.assertIn('Recovery troubleshooting', output)
        self.assertNotIn('try the flash again', output)

    def test_connection_failure(self):
        with patch.object(self.diag, 'connect_panda', side_effect=OSError('USB unavailable')), \
             contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertEqual(self.diag.main([]), 2)
        self.assertIn('check could not run', output.getvalue())

    def test_runtime_and_cleanup_failure(self):
        self.client.tester_present.side_effect = RuntimeError('USB lost')
        self.client.diagnostic_session_control.side_effect = RuntimeError('USB lost')
        self.panda.close.side_effect = RuntimeError('close failed')
        code, output = self.run_diag()
        self.assertEqual(code, 2)
        self.assertIn('Cleanup:', output)

    def test_scan_negative_response(self):
        self.client.tester_present.side_effect = Negative('unsupported')
        code, output = self.run_diag(['--scan'])
        self.assertEqual(code, 0)
        self.assertIn('not necessarily EPS', output)
        self.panda.close.assert_called_once()


class FlashTests(unittest.TestCase):
    def setUp(self):
        self.flash = load('eps_flash_test', 'flash.py')

    def test_optional_check_preserves_target_and_recovery(self):
        for success in (True, False):
            with patch('builtins.input', side_effect=['1', 'q']), \
                 patch.object(self.flash.subprocess, 'run') as run, \
                 contextlib.redirect_stdout(io.StringIO()) as output:
                self.flash.post_flash_menu({}, 1, eps_addr=0x18da30f1, flash_succeeded=success)
            command = run.call_args.args[0]
            self.assertIn('Optional EPS communication sanity check', output.getvalue())
            self.assertEqual(command[2:6], ['-b', '1', '--addr', '0x18da30f1'])
            self.assertEqual('--recovery' in command, not success)

    def test_dry_run_requires_success_status_and_markers(self):
        markers = self.flash.REAL_CLIENT_MARKER + '\n' + self.flash.DRY_RUN_OK_MARKER
        for rc, text, accepted in ((0, markers, True), (1, markers, False),
                                   (0, self.flash.DRY_RUN_OK_MARKER, False),
                                   (0, self.flash.REAL_CLIENT_MARKER, False)):
            with patch.object(self.flash, 'run_and_tee', return_value=(rc, text)), \
                 patch.object(self.flash, 'exit_with_op_stopped', side_effect=SystemExit(1)), \
                 contextlib.redirect_stdout(io.StringIO()):
                if accepted:
                    self.flash.run_dry_run('test.rwd', 1, {}, 'test')
                else:
                    with self.assertRaises(SystemExit):
                        self.flash.run_dry_run('test.rwd', 1, {}, 'test')

    def test_main_preserves_failed_flash_status(self):
        for rc in (0, 1):
            with patch.object(sys, 'argv', ['flash.py']), \
                 patch.object(self.flash, 'find_images', return_value=['test.rwd']), \
                 patch.object(self.flash, 'car_eps_fw', return_value=None), \
                 patch.object(self.flash, 'validate', return_value=True), \
                 patch('builtins.input', side_effect=['1', 'yes', '', 'FLASH']), \
                 patch.object(self.flash, 'stop_openpilot'), \
                 patch.object(self.flash, 'resolve_bus', return_value=1), \
                 patch.object(self.flash, 'rwd_can_address', return_value=0x18da30f1), \
                 patch.object(self.flash, 'choose_dry_run', return_value=False), \
                 patch.object(self.flash, 'run_real_flash', return_value=rc), \
                 patch.object(self.flash, 'flash_failure_menu', return_value=rc), \
                 patch.object(self.flash, 'post_flash_menu') as menu, \
                 contextlib.redirect_stdout(io.StringIO()) as output:
                with self.assertRaises(SystemExit) as exit_status:
                    self.flash.main()
                self.assertEqual(exit_status.exception.code, rc)
                self.assertEqual(menu.call_args.kwargs['flash_succeeded'], rc == 0)
                self.assertEqual('Firmware programming completed.' in output.getvalue(), rc == 0)

    def test_valid_v850_image_is_flashable(self):
        with tempfile.TemporaryDirectory(dir=TOOLS / 'tests') as folder:
            path = Path(folder) / 't6z.rwd'
            path.write_bytes(t6z_image())
            self.assertIsNone(self.flash.not_flashable_reason(str(path)))

    def run_main_with_status(self, status):
        with patch.object(sys, 'argv', ['flash.py']), \
             patch.object(self.flash, 'find_images', return_value=['test.rwd']), \
             patch.object(self.flash, 'car_eps_fw', return_value=None), \
             patch.object(self.flash, 'validate', return_value=status), \
             patch('builtins.input', side_effect=['1', 'yes', '', 'FLASH']), \
             patch.object(self.flash, 'stop_openpilot') as stop, \
             patch.object(self.flash, 'resolve_bus', return_value=1), \
             patch.object(self.flash, 'rwd_can_address', return_value=0x18da30f1), \
             patch.object(self.flash, 'choose_dry_run', return_value=False), \
             patch.object(self.flash, 'run_real_flash', return_value=0) as flash, \
             patch.object(self.flash, 'post_flash_menu'), \
             contextlib.redirect_stdout(io.StringIO()), self.assertRaises(SystemExit) as exit_status:
            self.flash.main()
        return exit_status.exception.code, stop, flash

    def test_failed_image_is_refused_before_stopping_openpilot(self):
        code, stop, flash = self.run_main_with_status(False)
        self.assertIn('refusing to flash', code)
        stop.assert_not_called()
        flash.assert_not_called()

    def test_manual_flashing_has_no_checksum_bypass(self):
        # The removed flag must be rejected by argparse before any image or Panda is touched.
        modules = dependencies()
        with tempfile.TemporaryDirectory(dir=TOOLS / 'tests') as folder:
            path = Path(folder) / 'image.rwd'
            path.write_bytes(image(8))
            with patch.dict(sys.modules, modules), \
                 patch.object(sys, 'argv', ['eps-update.py', str(path), '--danger', '--skip-checksum']), \
                 contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()) as err, \
                 self.assertRaises(SystemExit) as status:
                runpy.run_path(str(TOOLS / 'eps-update.py'), run_name='__main__')
            self.assertEqual(status.exception.code, 2)
            self.assertIn('--skip-checksum', err.getvalue())
            modules['panda'].Panda.assert_not_called()
        for name in ('eps-update.py', 'flash.py'):
            self.assertNotIn('skip_checksum', (TOOLS / name).read_text())

    def test_valid_image_never_skips_checksum(self):
        code, stop, flash = self.run_main_with_status(True)
        self.assertEqual(code, 0)
        flash.assert_called_once()
        self.assertNotIn('--skip-checksum', self.flash.run_eps_update('test.rwd', 1, danger=True))

    def test_eps_update_requires_panda_unless_mock(self):
        modules = dependencies()
        modules['panda'].Panda.side_effect = OSError('no panda')
        with tempfile.TemporaryDirectory(dir=TOOLS / 'tests') as folder:
            path = Path(folder) / 'test.rwd'
            path.write_bytes(image())
            with patch.dict(sys.modules, modules), \
                 patch.object(sys, 'argv', ['eps-update.py', str(path)]), \
                 contextlib.redirect_stdout(io.StringIO()) as output, self.assertRaises(SystemExit) as status:
                runpy.run_path(str(TOOLS / 'eps-update.py'), run_name='__main__')
        self.assertIn('Could not open the Panda', str(status.exception))
        self.assertNotIn('Using mock client', output.getvalue())

    def test_eps_update_rejects_unusable_block_length(self):
        modules = dependencies()
        client = Mock()
        client.read_data_by_identifier.return_value = b'A'
        client.security_access.return_value = b'\x00\x01'
        client.request_download.return_value = 2
        # A plain namespace, so eps-update's mock-client guard doesn't trip.
        modules['opendbc.car.uds'].UdsClient.return_value = types.SimpleNamespace(**{
            name: getattr(client, name) for name in ('read_data_by_identifier', 'security_access', 'tester_present',
            'diagnostic_session_control', 'routine_control', 'write_data_by_identifier', 'request_download', 'transfer_data')})
        with tempfile.TemporaryDirectory(dir=TOOLS / 'tests') as folder:
            path = Path(folder) / 'test.rwd'
            path.write_bytes(image())
            with patch.dict(sys.modules, modules), \
                 patch.object(sys, 'argv', ['eps-update.py', str(path), '--danger']), \
                 patch('time.sleep'), contextlib.redirect_stdout(io.StringIO()) as output, \
                 self.assertRaises(SystemExit) as status:
                runpy.run_path(str(TOOLS / 'eps-update.py'), run_name='__main__')
        self.assertEqual(status.exception.code, 1)
        self.assertIn('unusable max block length', output.getvalue())
        client.transfer_data.assert_not_called()

    def test_eps_update_dry_run_no_traceback_or_erase(self):
        modules = dependencies()
        client = Mock()
        client.read_data_by_identifier.return_value = b'A'
        client.security_access.return_value = b'\x00\x01'
        modules['opendbc.car.uds'].UdsClient.return_value = types.SimpleNamespace(**{
            name: getattr(client, name) for name in ('read_data_by_identifier', 'security_access',
            'tester_present', 'diagnostic_session_control', 'routine_control', 'transfer_data')})
        with tempfile.TemporaryDirectory(dir=TOOLS / 'tests') as folder:
            path = Path(folder) / 'test.rwd'
            path.write_bytes(image())
            with patch.dict(sys.modules, modules), \
                 patch.object(sys, 'argv', ['eps-update.py', str(path)]), \
                 patch('time.sleep'), contextlib.redirect_stdout(io.StringIO()) as output:
                with self.assertRaises(SystemExit) as status:
                    runpy.run_path(str(TOOLS / 'eps-update.py'), run_name='__main__')
                self.assertEqual(status.exception.code, 0)
        self.assertIn(self.flash.DRY_RUN_OK_MARKER, output.getvalue())
        self.assertNotIn('Traceback', output.getvalue())
        client.routine_control.assert_not_called()
        client.transfer_data.assert_not_called()
        client.diagnostic_session_control.assert_called_with(modules['opendbc.car.uds'].SESSION_TYPE.DEFAULT)

    def test_atm_plus_separator_normalization(self):
        self.assertEqual(self.flash.norm_fw('39990+TJB+A220\x00\x00'), '39990,TJB,A220')
        self.assertEqual(self.flash.norm_fw(b'39990-TJB-A220'), '39990,TJB,A220')
        modules = dependencies()
        with patch.dict(sys.modules, modules):
            update = load('eps_update_norm', 'eps-update.py')
        self.assertEqual(update._normalize_app_id(b'39990+TRW+A020\x00\x00'), b'39990,TRW,A020')
        fw = x5a(rom_crc_image(b'39990-TJB-A220'))
        self.assertEqual(update.get_seed_secret(fw, b'39990+TJB+A220\x00\x00'), b'\x00' * 6)


if __name__ == '__main__':
    unittest.main()
