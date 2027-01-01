"""Isolated fault tests. Neither Windows volumes nor real jobs are transfer targets."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
import zipfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import calibration_root as roots
import storage
from storage import Queue, Store, lock, references


class Storage(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name).resolve()
        self.local = self.base/'local'
        self.ext = self.base/'usb'
        self.ext.mkdir()
        self.connected = False
        self.space = {}
        env = patch.dict(os.environ, FLIGHTSIM_OFFLINE='0', FLIGHTSIM_STORAGE_MODE='AUTO',
                         FLIGHTSIM_BASELINE='', FLIGHTSIM_CALIBRATION_ROOT='')
        env.start()
        self.addCleanup(env.stop)
        self.s = Store(home=self.local, detect=lambda:self.ext if self.connected else None,
                       free=lambda root:self.space.get(root, 99*roots.GIB))
        self.q = Queue(self.s)

    def start(self, stage='Run', category='calibration-results'):
        j = self.q.start(stage, category, {'telemetry':500})
        self.key = j['id']
        self.out = Path(j['output'])
        self.src = self.out/'Report.md'
        self.src.write_bytes(b'original')
        self.dst = self.ext/category/self.key/self.src.name
        self.full = self.out.parent/(self.key+'.zip')
        self.tmp = self.out/'disposable'/'scratch.tmp'
        self.tmp.parent.mkdir()
        self.tmp.write_bytes(b'fixture')
        with zipfile.ZipFile(self.full,'x') as z:
            z.write(self.tmp,'disposable/scratch.tmp')
        return j

    def ready(self, stage='Run'):
        self.connected = False
        self.start(stage)
        self.q.finish(self.key)
        self.connected = True
        return self.key

    def state(self):
        return self.q.read(self.key)['state']

    def sync(self):
        result = self.q.sync()
        self.assertFalse(result['errors'], result)
        self.assertEqual(self.state(),'VERIFIED')
        self.assertEqual(self.src.read_bytes(), self.dst.read_bytes())
        return result['bytes']

    def test_recognised(self):
        self.connected = True
        self.assertEqual(self.s.choose(), self.ext)

    def test_absent(self):
        self.assertEqual(self.s.choose(),self.local)

    def drive(self, identity):
        root = self.ext/'FlightSimulator'
        (root/'calibration-results').mkdir(parents=True)
        with patch.object(roots.os,'listdrives',return_value=[str(self.ext)],create=True), \
                patch.object(roots,'volume',return_value=identity), \
                patch.object(roots.ctypes,'windll',create=True) as api, patch.object(sys,'platform','win32'):
            api.kernel32.GetDriveTypeW.return_value = 3
            return roots.discover()

    def test_wrong_serial_same_label(self):
        self.assertIsNone(self.drive((roots.GUID,0,'NTFS','TOSHIBA EXT')))

    def test_reassigned_mount(self):
        self.assertEqual(self.drive(roots.IDENTITY), self.ext/'FlightSimulator')

    def test_forced_local(self):
        self.connected = True
        self.s.mode = 'LOCAL'
        self.assertEqual(self.s.choose(),self.local)

    def test_forced_external(self):
        self.s.mode = 'EXTERNAL'
        self.assertRaises(OSError,self.s.choose)
        self.connected = True
        self.assertEqual(self.s.choose(), self.ext)

    def test_local_limit(self):
        self.space[self.local] = 21*roots.GIB
        self.assertRaises(OSError,self.s.choose,2*roots.GIB)

    def test_external_limit(self):
        self.ready()
        self.space[self.ext] = 19*roots.GIB
        self.assertEqual(self.s.choose(),self.local)
        self.assertIn(self.key,self.q.sync()['errors'])
        self.assertFalse(self.dst.exists())

    def test_completion_stable_root(self):
        self.start()
        self.connected = True
        self.assertEqual(self.q.finish(self.key)['state'],'READY')
        self.assertFalse(self.dst.exists())

    def test_multiple_pending(self):
        keys = {self.ready('One'),self.ready('Two')}
        self.assertEqual(set(self.q.sync()['jobs']), keys)

    def test_transfer(self):
        self.ready()
        self.assertGreater(self.sync(),0)
        self.assertTrue(Path(self.q.read(self.key)['receipt']).exists())

    def test_idempotent(self):
        self.ready()
        self.sync()
        self.assertEqual(self.sync(),0)

    def test_identical_existing(self):
        self.ready()
        self.dst.parent.mkdir(parents=True)
        self.dst.write_bytes(self.src.read_bytes())
        stamp = self.dst.stat().st_mtime_ns
        self.sync()
        self.assertEqual(self.dst.stat().st_mtime_ns,stamp)

    def test_conflict(self):
        self.ready()
        self.dst.parent.mkdir(parents=True)
        self.dst.write_bytes(b'other')
        self.q.sync()
        self.assertEqual(self.state(),'CONFLICT')
        self.assertEqual(self.dst.read_bytes(),b'other')
        self.assertEqual(self.src.read_bytes(),b'original')

    def test_bad_source(self):
        self.ready()
        self.full.write_bytes(b'bad')
        self.assertIn(self.key,self.q.sync()['errors'])
        self.assertFalse(self.dst.exists())

    def test_bad_destination(self):
        self.ready()
        self.sync()
        (self.dst.parent.parent/self.full.name).write_bytes(b'corrupt')
        self.assertIn(self.key,self.q.sync(verify=True)['errors'])
        self.assertEqual(self.state(),'FAILED')
        self.assertTrue(zipfile.is_zipfile(self.full))

    def test_interrupted_copy(self):
        self.ready()
        with patch.object(storage.os,'fsync',side_effect=[None,OSError('disconnect'),None]):
            self.assertIn(self.key,self.q.sync()['errors'])
        self.assertTrue(list((self.ext/'scratch/sync-incoming').glob('*.partial')))
        self.sync()

    def test_interrupted_verification(self):
        self.ready()
        original = storage.check_zip
        def check(path,tick):
            if path.is_relative_to(self.ext):
                self.connected = False
            return original(path,tick)
        with patch.object(storage,'check_zip',check):
            self.assertIn(self.key,self.q.sync()['errors'])
        self.assertEqual(self.state(),'FAILED')
        self.connected = True
        self.sync()

    def test_interrupted_manifest(self):
        self.ready()
        original = os.replace
        def interrupt(src,dst):
            if json.loads(src.read_bytes())['state']=='VERIFIED':
                raise KeyboardInterrupt
            original(src,dst)
        with patch.object(os,'replace',interrupt):
            self.assertRaises(KeyboardInterrupt,self.q.sync)
        self.assertEqual(self.state(),'SYNCING')
        self.q = Queue(self.s)
        self.assertEqual(self.sync(),0)

    def test_restart(self):
        self.ready()
        with patch.object(storage,'publish',side_effect=KeyboardInterrupt):
            self.assertRaises(KeyboardInterrupt,self.q.sync)
        self.q = Queue(self.s)
        self.sync()

    def test_concurrent(self):
        with lock(self.local,'sync'):
            self.assertRaises(BlockingIOError,self.q.sync)

    def test_active(self):
        self.start()
        self.connected = True
        self.assertFalse(self.q.sync()['jobs'])
        self.assertEqual(self.state(),'RUNNING')

    def test_changed_during_transfer(self):
        self.ready()
        original = self.q.copy
        def mutate(*args):
            original(*args)
            self.src.write_bytes(b'changed')
        with patch.object(self.q,'copy',mutate):
            self.assertIn(self.key,self.q.sync()['errors'])
        self.assertEqual(self.state(),'FAILED')

    def reference(self, rev, data=None):
        row = dict(archive=rev+'.zip',revision=rev,member='a',size=1,
                   sha256=hashlib.sha256(rev.encode()).hexdigest())
        if data:
            target = self.local/'baseline-cache'/rev
            target.mkdir()
            (target/'a').write_bytes(data)
        return row

    def lookup(self,*rows):
        return list(references(self.s,selected=rows,history=self.base/'history'))

    def test_missing_reference(self):
        self.assertIn('x.zip',self.lookup(self.reference('x'))[0]['status'])

    def test_two_revisions(self):
        rows = self.lookup(self.reference('x',b'x'),self.reference('y',b'y'))
        self.assertEqual([r['status'] for r in rows],['OK','OK'])
        self.assertNotEqual(rows[0]['path'],rows[1]['path'])

    def test_reject_wrong_revision(self):
        self.reference('x',b'x')
        self.assertIn('Wrong member',self.lookup(self.reference('y',b'x'))[0]['status'])

    def test_cleanup_preview(self):
        self.ready()
        self.sync()
        self.assertEqual(self.q.cleanup(self.key)['bytes'],7)
        self.assertTrue(self.tmp.exists())

    def test_unique_failure(self):
        self.start()
        self.q.finish(self.key,'failure')
        self.assertRaises(ValueError,self.q.cleanup,self.key,True)
        self.assertTrue(self.tmp.exists())

    def test_protect_backups(self):
        self.ready()
        self.sync()
        self.q.cleanup(self.key,True)
        self.assertFalse(self.tmp.exists())
        self.assertTrue(self.full.is_file() and self.src.is_file())
        self.assertFalse(self.q.sync(verify=True)['errors'])

    def test_auto_reversible(self):
        self.ready()
        with patch.object(storage,'Store',return_value=self.s),patch.object(subprocess,'Popen') as launch,patch('builtins.print'):
            storage.main(['pause'])
            storage.main(['auto'])
            self.assertEqual(self.state(),'READY')
            storage.main(['resume'])
            launch.assert_not_called()
            self.assertEqual(self.state(),'READY')
            storage.main(['auto'])
            self.assertEqual(self.state(),'VERIFIED')

    def test_permission(self):
        self.ready()
        with patch.object(self.q,'copy',side_effect=PermissionError):
            self.assertIn(self.key,self.q.sync()['errors'])
        self.assertTrue(self.src.exists())

    def test_external_loss(self):
        self.connected = True
        self.start()
        self.connected = False
        self.assertRaises(OSError,self.q.finish,self.key)
        self.assertEqual(self.state(),'INCOMPLETE')

    def test_read_only(self):
        self.connected = True
        with patch.object(self.s,'probe',side_effect=PermissionError):
            self.assertEqual(self.s.choose(),self.local)

    def test_benchmark_pause(self):
        self.start(category='benchmarks')
        self.assertRaises(BlockingIOError,self.q.sync)

    def test_preview(self):
        self.ready()
        self.assertGreater(self.q.sync(dry=True)['bytes'],0)
        self.assertEqual(self.state(),'READY')
        self.assertFalse(self.dst.exists())

    def test_invalid_manifest(self):
        self.start()
        with zipfile.ZipFile(self.full,'a') as z:
            z.writestr('Manifest.csv','file,bytes,sha256\ndisposable/scratch.tmp,7,abcd\n')
        self.assertRaises(ValueError,self.q.finish,self.key)

    def test_budget(self):
        self.assertRaises(OSError,self.s.choose,51*roots.GIB)

    def test_reservations(self):
        self.q.start('Big','handover',{'size':30*roots.GIB})
        self.assertRaises(OSError,self.q.start,'Next','handover',{'size':21*roots.GIB})


    def flight(self, dry=False, code=0):
        with patch.object(storage, 'catalog', return_value=[]), patch.object(storage, 'references', return_value=[]):
            result, actual = self.q.preflight(dry)
        self.assertEqual(actual, code, result)
        return result

    def test_preflight_absent(self):
        self.ready()
        self.connected = False
        result = self.flight()
        self.assertEqual(result['root'],str(self.local))
        self.assertEqual(result['pending'],[self.key])

    def test_preflight_unknown(self):
        self.s.detect = lambda: self.drive(('other',0,'NTFS','TOSHIBA EXT'))
        # discover is called more than once
        unknown = self.s.detect()
        self.s.detect = lambda: unknown
        self.assertEqual(self.flight()['root'],str(self.local))

    def test_preflight_remount(self):
        self.ready()
        moved = self.drive(roots.IDENTITY)
        self.s.detect = lambda:moved
        self.assertEqual(self.flight()['root'],str(moved))
        self.assertTrue((moved/self.dst.relative_to(self.ext)).is_file())

    def test_preflight_empty_history(self):
        self.connected = True
        with patch.object(storage,'measure',side_effect=AssertionError):
            self.assertEqual(self.flight()['bytes'],0)

    def test_preflight_multi(self):
        ids = [self.ready('First'), self.ready('Other')]
        self.assertEqual(set(self.flight()['jobs']),set(ids))
        self.assertTrue(self.full.exists())
        self.assertEqual(self.flight()['jobs'],{})

    def test_preflight_unsealed(self):
        self.start('Aborted')
        self.q.finish(self.key,'failed')
        self.start('Active')
        self.connected = True
        r = self.flight()
        self.assertEqual({v[0] for v in r['attention'].values()},{'INCOMPLETE','RUNNING'})
        self.assertFalse(r['jobs'])

    def test_preflight_recover(self):
        self.ready()
        def disconnect(*args):
            self.connected = False
            raise OSError('test disconnect')
        with patch.object(self.q,'copy',side_effect=disconnect):
            self.assertEqual(self.flight(code=1)['root'],str(self.local))
        self.assertEqual(self.state(),'FAILED')
        self.connected = True
        self.assertGreater(self.flight()['bytes'],0)
        self.assertEqual(self.state(),'VERIFIED')
        self.assertTrue(self.src.exists())

    def test_preflight_preserve_conflict(self):
        self.ready()
        self.dst.parent.mkdir(parents=True)
        self.dst.write_bytes(b'hold')
        self.assertTrue(self.flight(code=1)['errors'])
        self.assertEqual(self.flight(code=1)['eligible'],[])
        self.assertEqual(self.dst.read_bytes(),b'hold')
        self.assertEqual(self.src.read_bytes(),b'original')

    def test_preflight_corrupt(self):
        self.ready()
        self.full.write_bytes(b'broken')
        self.assertTrue(self.flight(code=1)['errors'])
        self.assertTrue(self.full.exists())
        self.assertFalse(self.dst.exists())

    def test_preflight_forced(self):
        self.ready()
        self.s.mode='LOCAL'
        self.assertEqual(self.flight()['root'],str(self.local))
        self.s.mode='EXTERNAL'
        self.connected=False
        self.assertIsNone(self.flight(code=2)['root'])
        self.connected=True
        self.assertGreater(self.flight()['bytes'],0)

    def test_preflight_capacity(self):
        self.ready()
        self.space[self.ext]=10*roots.GIB
        self.assertEqual(self.flight(code=1)['root'],str(self.local))
        self.assertEqual(self.state(),'READY')
        self.space[self.local]=10*roots.GIB
        self.assertIsNone(self.flight(code=2)['root'])

    def test_preflight_concurrent(self):
        self.ready()
        with lock(self.local,'sync'):
            self.assertTrue(self.flight(code=1)['busy'])
            self.assertTrue(self.flight(True,1)['busy'])
        self.assertEqual(self.state(),'READY')

    def test_preflight_preview(self):
        self.ready()
        def inventory():
            return {p:p.stat().st_mtime_ns for p in self.base.rglob('*')}
        before=inventory()
        with patch.object(self.s,'probe',side_effect=AssertionError):
            self.assertGreater(self.flight(True)['bytes'],0)
        self.assertEqual(before,inventory())
        self.assertEqual(self.state(),'READY')

    def test_preflight_exit(self):
        with patch.object(storage,'Store',return_value=self.s),patch('builtins.print'):
            self.assertEqual(storage.main(['preflight','--dry-run']),0)
            self.s.mode='EXTERNAL'
            self.assertEqual(storage.main(['preflight']),2)
            self.s.mode='AUTO'
            self.ready()
            self.full.write_bytes(b'bad')
            self.assertEqual(storage.main(['preflight']),1)

    def test_preflight_cache_scope(self):
        with patch.object(storage,'references',return_value=[]) as refs:
            self.q.preflight(True)
            refs.assert_called_once_with(self.s,cache_only=True)

    def test_no_start_worker(self):
        self.ready()
        with patch.object(storage,'Store',return_value=self.s),patch.object(subprocess,'Popen') as launch,patch('builtins.print'):
            storage.main(['start','Active','--telemetry-mib','1'])
            launch.assert_not_called()
        self.assertEqual(self.state(),'READY')


if __name__=='__main__':
    unittest.main(verbosity=2)
