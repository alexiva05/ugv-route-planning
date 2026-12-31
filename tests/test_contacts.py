import io
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.sensors.contacts import ContactLog, classify


class ContactsTests(unittest.TestCase):
    def setUp(self):
        self.roots = "/Robot", "/Plane", "/Field"
        self.stream = io.StringIO()
        self.log = ContactLog(self.stream, *self.roots)

    def test_pair_order_and_prefix(self):
        self.assertEqual(classify("/Field/Bed", "/Robot", *self.roots), "field")
        self.assertEqual(classify("/Robot/Leg", "/Plane", *self.roots), "ground")
        self.assertEqual(classify("/Robot/L", "/Robot/R", *self.roots), "internal")
        for a,b in (("/Robot2", "/Field"), ("/Robot", "/Field2"), ("/Plane", "/Field")):
            with self.assertRaises(ValueError):
                classify(a, b, *self.roots)

    def test_count_active_steps_not_headers(self):
        self.log.begin(1)
        for side in ("Left", "Right"):
            self.log.record("/Robot/"+side, "/Plane", [0.001, -0.003], "found")
        self.log.record("/Field/Bed", "/Robot", [], "lost")
        self.log.begin(2)
        self.log.record("/Field/Bed", "/Robot", [0.0001], "found")
        self.log.record("/Robot", "/Field/Bed", [-0.0001], "persist")
        result = self.log.summary()
        self.assertEqual(result["field_steps"], 1)
        self.assertEqual(result["first_field_step"], 2)
        self.assertEqual(result["ground_steps"], 1)
        self.assertEqual(result["reports"], {"ground": 2, "field": 2})
        self.assertIn("-0.003", self.stream.getvalue())
        self.assertNotIn("lost", self.stream.getvalue())

    def test_missing_telemetry_is_not_contact_free(self):
        self.log.begin(1)
        with self.assertRaises(RuntimeError):
            self.log.summary()
        with self.assertRaises(ValueError):
            self.log.begin(3)
        with self.assertRaises(ValueError):
            self.log.record("/Robot", "/Plane", [math.nan], "found")
        self.log.error = ValueError("callback error")
        with self.assertRaises(RuntimeError):
            self.log.check()


class AuditTests(unittest.TestCase):
    def test_require_ground_on_both_tracks_and_verify_totals(self):
        import json
        from ugv_route_planning.experiments.contact_audit import audit_rows
        meta = dict(physics_dt_s=1/60, field_reference="./field.usda:/Field", floor="/Plane",
                    contacts=dict(threshold=0, probe=False, bodies=["/R", "/R/P", "/R/N"]))
        stream = io.StringIO()
        log = ContactLog(stream, "/R", "/Plane", "/World/Field")
        log.begin(1)
        log.record("/Plane", "/R/P", [-.01], "CONTACT_FOUND")
        result = dict(physics_executed=True, contact_events_measured=True, elapsed_sim_s=1/60)
        def audit():
            result["contacts"] = json.loads(json.dumps(log.summary()))
            return audit_rows(io.StringIO(stream.getvalue()), meta, result)
        with self.assertRaises(ValueError):
            audit()
        log.record("/R/N", "/Plane", [-.01], "CONTACT_FOUND")
        self.assertEqual(audit()["field_steps"], 0)
        log.record("/World/Field/Bed", "/R/P", [-.01], "CONTACT_PERSIST")
        self.assertEqual(audit()["field_steps"], 1)
        result["contacts"]["field_steps"] = 0
        with self.assertRaises(ValueError):
            audit_rows(io.StringIO(stream.getvalue()), meta, result)
