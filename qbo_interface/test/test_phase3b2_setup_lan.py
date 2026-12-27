"""Regression for certificate signing with or without a CA serial file."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from qbo_interface.network import LanConfig
from scripts import setup_lan


class TestSetupLAN(unittest.TestCase):
    def test_optional_ca_serial_file(self):
        real_run = subprocess.run
        for serial_present in (True, False):
            with self.subTest(serial_present=serial_present), tempfile.TemporaryDirectory() as home:
                def run(cmd, **kwargs):
                    result = real_run(cmd, **kwargs)
                    if cmd[:3] == ['openssl', 'x509', '-req']:
                        serial = Path(kwargs['cwd']) / 'ca.srl'
                        if serial_present:
                            serial.touch(exist_ok=True)
                        else:
                            serial.unlink(missing_ok=True)
                    return result

                previous_umask = os.umask(0o077)
                try:
                    with patch.dict(os.environ, {'HOME': home}), \
                         patch.object(sys, 'argv', ['setup_lan.py', '192.168.10.2/24']), \
                         patch.object(setup_lan.getpass, 'getpass', side_effect=['fixture_password'] * 2), \
                         patch.object(setup_lan.subprocess, 'check_output',
                                      return_value='[{"addr_info":[{"family":"inet","local":"192.168.10.2","prefixlen":24}]}]'), \
                         patch.object(setup_lan.subprocess, 'run', side_effect=run):
                        setup_lan.main()
                    directory = Path(home) / '.config/qbo_interface/lan'
                    config = LanConfig.load(directory)
                    self.assertTrue(config.verify('fixture_password'))
                    self.assertFalse((directory / 'ca.key').exists())
                    self.assertFalse((directory / 'ca.srl').exists())
                    subprocess.run(['openssl', 'verify', '-CAfile', str(directory / 'ca.crt'),
                                    '-verify_ip', '192.168.10.2', str(directory / 'server.crt')],
                                   check=True, capture_output=True)
                finally:
                    os.umask(previous_umask)
