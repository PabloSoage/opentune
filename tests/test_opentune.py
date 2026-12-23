"""Run with: python -m unittest discover tests. Tests that need the firmware images skip without local.toml."""
import struct
import unittest

import numpy as np

from opentune import fit, search, timing, vehicles
from opentune.ecu import Bosch, Denso, Table
from opentune.engine import Ambient, Engine, Geometry, Params

LOCAL = (vehicles.ROOT / "local.toml").exists()


def engine(**kw):
    return Engine(Geometry(4, 0.08, 0.09, 0.14, 17), Params(**kw), lambda n, q, bar: q / bar * 0.09 * n,
                  lambda n: 0.01 * n, Ambient())


class Maps(unittest.TestCase):
    def test_lookup_interpolates_and_holds_the_edges(self):
        t = Table("t", np.array([0.0, 10]), np.array([0.0, 100]), np.array([[0.0, 10], [100, 110]]))
        self.assertAlmostEqual(float(t(5, 50)), 55)
        self.assertAlmostEqual(float(t(-5, 500)), 100)
        c = Table("c", np.array([0.0, 10, 20]), None, np.array([1.0, 3, 3]))
        self.assertAlmostEqual(float(c(5)), 2)


class Checksums(unittest.TestCase):
    def test_denso(self):
        d = bytearray(np.random.default_rng(1).bytes(0x180000))
        d[0x7010:0x701A] = b"AX36NCLSW4"
        d[0x701A:0x701C] = b"20"
        for h, (a, b) in zip(Denso.HEADERS, [(0x8000, 0x8FFF), (0x9000, 0x9FFF), (0xA000, 0xAFFF), (0xB000, 0xBFFF)]):
            struct.pack_into(">II", d, h, a, b)
        e = Denso(bytes(d))
        self.assertFalse(e.checksums_ok(d))
        e.fix(d)
        self.assertTrue(e.checksums_ok(d))

    def test_bosch(self):
        d = bytearray(0x400000)
        d[0x10:0x20] = b"10SW0000001248XX"
        d[0x20:0x22] = b"XX"
        d[0x1000:0x1100] = bytes(range(256))
        for h, (a, b) in zip(Bosch.HEADERS, [(0x1000, 0x1FFF), (0x3000, 0x3FFF)]):
            struct.pack_into("<II", d, h + 0x38, Bosch.base + a, Bosch.base + b)
        e = Bosch(bytes(d))
        e.fix(d)
        self.assertTrue(e.checksums_ok(d))
        d[0x1001] ^= 1
        self.assertFalse(e.checksums_ok(d))


class Physics(unittest.TestCase):
    def setUp(self):
        self.p = lambda **k: engine().run(*(k.get(n, d) for n, d in (("rpm", 2500), ("q", 45), ("boost", 230), ("rail", 1400), ("soi", 5))))

    def test_directions(self):
        base = self.p()
        self.assertGreater(self.p(q=50).torque, base.torque)
        self.assertGreater(self.p(q=50).egt, base.egt)
        self.assertGreater(self.p(soi=9).pmax, base.pmax)
        self.assertLess(self.p(soi=9).egt, base.egt)
        self.assertLess(self.p(boost=250).egt, base.egt)
        self.assertGreater(self.p(boost=250).pre_turbine, base.pre_turbine)

    def test_energy_is_not_created(self):
        p = self.p()
        self.assertLess(float(p.inner) * 4 * np.pi / 4, 45e-6 * 42.8e6 * 0.55)
        self.assertGreater(float(p.bsfc), 180)

    def test_the_heat_adds_up(self):
        p = self.p()
        self.assertAlmostEqual(sum(float(x) for x in p.energy.values()), 1, places=6)
        self.assertAlmostEqual(float(p.efficiency), 3600 / (float(p.bsfc) * 42.8), places=4)
        self.assertTrue(all(float(x) > 0 for k, x in p.energy.items() if k != "gas exchange"))
        self.assertLess(float(p.p_comp), float(p.pmax))

    def test_best_timing_is_inside_the_sweep_and_better(self):
        e = engine()
        p = e.run(np.array([2000.0, 3500]), 45, 230, 1400, np.array([0.0, 3]))
        for r in timing.analyse(e, p):
            self.assertFalse(r["best_at_edge"])
            self.assertGreaterEqual(r["best"], r["efficiency"])
            self.assertLessEqual(r["knee_soi"], r["best_soi"])
            self.assertGreater(r["pmax_per_deg"], 0)
            self.assertLess(r["egt_per_deg"], 0)

    def test_no_torque_from_fuel_without_air(self):
        rich, richer = self.p(q=90), self.p(q=110)
        self.assertLess(float(richer.torque / rich.torque), 1.02)

    def test_anchoring_gives_the_ecu_torque(self):
        e = engine()
        n = np.array([1500.0, 2500, 3500])
        s = e.run(n, 45, 230, 1400, 5)
        a, _ = e.anchored(s, np.array([250.0, 260, 230]), np.array([20.0, 25, 30]))
        r = a.run(n, 45, 230, 1400, 5)
        np.testing.assert_allclose(r.inner, [250, 260, 230], rtol=1e-6)
        np.testing.assert_allclose(r.torque, [230, 235, 200], rtol=1e-6)


class Search(unittest.TestCase):
    def test_smooth_never_rises_above(self):
        y = np.array([1, 5, 2, 6, 6, 3.0])
        self.assertTrue((search.smooth(y) <= y + 1e-12).all())

    def test_wanted_curve_has_both_figures(self):
        n = np.arange(1400, 4401, 100.0)
        s = engine().run(n, 40, 220, 1300, 5)
        t = search.wanted(n, s, 150, 330, (1600, 2000), 2500, 4000)
        self.assertAlmostEqual(t.max(), 330, places=3)
        self.assertAlmostEqual((t * n / 9549.3 * 1.35962).max(), 150, places=1)
        self.assertEqual(t[0], s.torque[0])

    def test_optimum_weighs_effort(self):
        e = np.linspace(0, 1, 101)
        kw = 100 + 10 * e
        self.assertAlmostEqual(e[search.optimum(e, kw, 100)], 0.5, places=2)
        self.assertLess(search.optimum(e, kw, 100, weight=3), search.optimum(e, kw, 100))

    def test_lag_settles(self):
        t = np.arange(0, 100.0)
        self.assertAlmostEqual(fit.lagged(t, np.r_[0, np.ones(99)], 5)[-1], 1, places=6)


@unittest.skipUnless(LOCAL, "needs local.toml and the images")
class Vehicles(unittest.TestCase):
    def test_candidate_stays_inside_the_limits_and_its_checksums_hold(self):
        for name in ("cayenne", "astra"):
            with self.subTest(name):
                from opentune.ecu import Image
                v = vehicles.get(name)
                self.assertTrue(v.image.ecu.checksums_ok(v.image.data))
                eng, quality = v.fit()
                self.assertLess(quality["torque_rms_pct"], 4)
                stock = v.curve(eng)
                lim = v.limits(stock, eng)
                c = search.candidates(eng, v, v.rpm, stock, lim, v.space)
                tuned = search.curve(eng, v, c, lim, v.rpm, stock, 0.3)
                self.assertLess(max(x.max() for x in lim.excess(tuned, 1).values()), 0.005)
                self.assertGreater(tuned.kw.max(), stock.kw.max())
                image = Image(v.image.path, v.a2l)
                v.write(image, stock, tuned)
                image.ecu.fix(image.data)
                self.assertTrue(image.ecu.checksums_ok(image.data))
                v.use(image)
                got = v.curve(eng)
                if name == "astra":
                    np.testing.assert_allclose(got.q[1:-1], tuned.q[1:-1], rtol=0.02)
                else:
                    np.testing.assert_allclose(got.boost, tuned.boost, rtol=0.01)


    def test_squeeze_gives_more_than_stock_and_keeps_its_margin(self):
        v = vehicles.get("astra")
        eng, _ = v.fit()
        stock = v.curve(eng)
        lim = v.limits(stock, eng)
        c = search.candidates(eng, v, v.rpm, stock, lim, v.space)
        p, effort, tried = search.squeeze(eng, v, c, v.limits, lim, v.rpm, stock, v.spread, runs=30)
        self.assertGreater(effort, 0)
        self.assertGreater(p.kw.max(), stock.kw.max())
        self.assertLessEqual(next(x for e, _, x in tried if e == effort), 0.05)
        self.assertLess(max(x.max() for x in lim.tight(effort).excess(p, 1).values()), 0.01)

    def test_a_stretched_opening_map_delivers_more(self):
        """The factory map gives back what is asked, beyond its end too; one 5 % longer gives more."""
        from opentune.ecu import Table
        from opentune.injector import Injector
        y = np.array([0, 20, 60, 100.0])
        t = Table("t", np.array([500, 2000.0]), y, np.outer(150 + 8 * y, [2, 1.0]))
        i = Injector(t, 1, 0.835)
        q = np.array([20.0, 50, 80])
        np.testing.assert_allclose(i.delivered(t, q, 1500), q)
        more = i.delivered(Table("u", t.x, y, t.z * 1.05), q, 1500)
        self.assertTrue(np.all(more > q * 1.049))
        self.assertAlmostEqual(more[-1] / 0.835, ((150 + 8 * 80 / 0.835) * 1.05 - 150) / 8, delta=0.2)

    def test_predicts_the_factory_125_hp_version(self):
        """Same engine and turbo, only more fuel. The model was fitted to the 110 hp one alone."""
        v = vehicles.get("astra")
        eng, _ = v.fit()
        p = v.sibling(eng)
        self.assertAlmostEqual(p.kw.max() * 1.35962, 125, delta=4)
        self.assertAlmostEqual(p.torque.max(), 280, delta=8)

    def test_goals_are_reached_inside_the_limits(self):
        from opentune.ecu import Image
        for name in ("astra", "cayenne"):
            with self.subTest(name):
                v = vehicles.get(name)
                eng, _ = v.fit()
                stock = v.curve(eng)
                lim = v.limits(stock, eng)
                c = search.candidates(eng, v, v.rpm, stock, lim, v.space)
                if name == "astra":
                    p, goal = search.meet(eng, v, c, lim, v.rpm, stock, 150, 330, v.launch, v.plateau)
                    self.assertGreater(p.kw.max() * 1.35962, 149)
                    self.assertGreater(p.torque.max(), 329)
                else:
                    v.use(Image(v.files["driven"], v.a2l))
                    goal = np.maximum(v.curve(eng).torque, stock.torque)
                    v.use(v.image)
                if name == "cayenne":
                    p = search.reach(eng, v, c, lim, v.rpm, stock, goal)
                self.assertLess(max(x.max() for x in lim.excess(p, 1).values()), 0.01)
                high = v.rpm >= 2000
                # the two figures are the goal; the straight line between them may sag a little
                self.assertLess((goal - p.torque)[high].max(), (0.03 if name == "astra" else 0.01) * goal.max())
                image = Image(v.image.path, v.a2l)
                v.write(image, stock, p)
                v.use(image)
                for a, b in ((v.boost(v.rpm, p.q), p.boost), (v.rail(v.rpm, p.q), p.rail)):
                    np.testing.assert_allclose(a[high], b[high], rtol=0.02)
                np.testing.assert_allclose(v.soi(v.rpm, p.q)[high], p.soi[high], atol=1.2)


if __name__ == "__main__":
    unittest.main()
