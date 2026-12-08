import contextlib
import io
import json
import unittest
from unittest.mock import patch

import connect_ttuwifi as helper


class API:
    def __init__(self, fail=False):
        self.fail = fail
        self.events = []
        self.saved = None
    def GetDeviceByIpIface(self, device): return '/device'
    def RequestScan(self, options): self.events.append('scan')
    def GetAllAccessPoints(self): return ['/ap']
    def Get(self, interface, key):
        if key == 'Ssid': return b'ttuwifi'
        if key == 'State': return 4 if self.fail else 2
        if key == 'ActiveConnection': return '/active'
        raise AssertionError(key)
    def AddConnectionUnsaved(self, profile):
        self.saved = profile
        self.events.append('temporary')
        return '/profile'
    def CheckpointCreate(self, devices, timeout, flags):
        assert timeout == 120 and list(devices) == ['/device']
        self.events.append('checkpoint')
        return '/checkpoint'
    def ActivateConnection(self, *args):
        self.events.append('activate')
        return '/active'
    def GetSettings(self):
        result = {key:dict(value) for key,value in self.saved.items()}
        result['802-1x'].pop('password')
        return result
    def GetSecrets(self, setting): return {'802-1x': {'password': 'test-only-secret'}}
    def Update(self, profile):
        assert profile['802-1x']['password'] == 'test-only-secret'
        assert profile['connection']['autoconnect']
        self.events.append('save')
    def CheckpointDestroy(self, path): self.events.append('destroy')
    def CheckpointRollback(self, path): self.events.append('rollback')
    def Delete(self): self.events.append('delete')
    def get_object(self, *args): return self


class SetupTests(unittest.TestCase):
    def run_helper(self, confirm, fail=False):
        api = API(fail)
        stdin = io.StringIO(json.dumps({'identity':'test-only-account','password':'test-only-secret'})+'\n'+json.dumps({'confirm':confirm})+'\n')
        output = io.StringIO()
        with patch.object(helper.os, 'geteuid', return_value=0), patch.object(helper.sys, 'stdin', stdin), \
             patch.object(helper.dbus, 'SystemBus', return_value=api), \
             patch.object(helper.dbus, 'Interface', side_effect=lambda obj, name: api), \
             patch.object(helper.select, 'select', return_value=([stdin],[],[])), \
             contextlib.redirect_stdout(output):
            result=helper.main()
        self.assertNotIn('test-only-secret', output.getvalue())
        self.assertNotIn('test-only-account', output.getvalue())
        return result, api.events

    def test_confirm_saves_after_connect(self):
        result, events=self.run_helper(True)
        self.assertEqual(result,0)
        self.assertEqual(events,['scan','temporary','checkpoint','activate','save','destroy'])

    def test_cancel_restores_without_saving(self):
        result, events=self.run_helper(False)
        self.assertEqual(result,1)
        self.assertEqual(events,['scan','temporary','checkpoint','activate','rollback','destroy','delete'])

    def test_failed_auth_restores_without_saving(self):
        result, events=self.run_helper(True,fail=True)
        self.assertEqual(result,1)
        self.assertIn('rollback',events)
        self.assertNotIn('save',events)

    def test_profile_requires_school_certificate_domain(self):
        data=helper.profile('test-only-account','test-only-secret','test-uuid')
        self.assertEqual(data['802-1x']['domain-suffix-match'],'ttu.edu.tw')
        self.assertEqual(bytes(data['802-1x']['ca-cert']),b'file:///etc/ssl/certs/ca-certificates.crt\0')
        self.assertFalse(data['connection']['autoconnect'])

if __name__ == '__main__': unittest.main()
