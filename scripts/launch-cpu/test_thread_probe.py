import unittest
from thread_probe import report, script


def trial(epoch=1500, pid=9):
    # Boundary samples include CPU before launch completion and after visibility.
    rows = [(90, 1, 1), (100, 10, 1), (105, 10, 1), (110, 10, 3),
            (115, 10, 4), (120, 14, 1), (125, 18, 1), (132, 22, 1)]
    prefix = f"{epoch} {pid}"
    return "\n".join([f"main_begin {prefix} 700000",
                      *(f"maincpu {prefix} 77 {ms*1000} {cpu*1000000} 0 {state} 31 5"
                        for ms, cpu, state in rows),
                      f"launch {prefix} 80 95 100 125 127"])


class ProbeTest(unittest.TestCase):
    def test_guard_and_marker_before_visible(self):
        js = ("if (!pid || existing.includes(pid)) break\n"
              "    const returned = elapsed()\n    while (!visible(pid)) waitStep()")
        body = script(js, "/tmp/a b")
        self.assertIn(" | '/tmp/a b'", body)
        self.assertLess(body.index("existing.includes"), body.index("main_begin"))
        self.assertLess(body.index("main_begin"), body.index("visible("))
        with self.assertRaises(ValueError):
            script(js.replace("!pid", "false"), "bin")

    def test_timing_and_state(self):
        rows = report(trial() + "\n" + trial(5500, 10))
        self.assertEqual([r["pid"] for r in rows], [9, 10])
        for r in rows:
            self.assertEqual(r["cpu_ms"], 8)
            self.assertEqual(r["covered_ms"], 25)
            self.assertEqual(r["waiting_samples"], 2)
            self.assertEqual(r["flat_run_pairs"], 1)
            self.assertIsNone(r["scheduler_wait_ms"])
            self.assertFalse(r["partial"])

    def test_bad_data(self):
        for bad in [trial().replace("77 105000", "80 105000"),
                    trial().replace("110000 10000000", "110000 3000000"),
                    trial().replace("launch 1500 9", "launch 1500 8"),
                    trial().replace(" 100 125 ", " 140 180 "),
                    trial().split("launch ")[0],
                    "main_begin 1500 9 700000\nmaincpu_error 1500 9 3"]:
            with self.assertRaises(ValueError):
                report(bad)

    def test_partial_coverage(self):
        r, = report(trial().replace(" 100 125 127", " 100 200 201"))
        self.assertTrue(r["partial"])
        self.assertEqual(r["sampled_to_ms"], 132)


if __name__ == "__main__":
    unittest.main()
