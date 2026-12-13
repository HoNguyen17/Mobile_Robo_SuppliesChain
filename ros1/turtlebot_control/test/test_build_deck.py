"""build_deck.py (ADR-025): a valid .pptx from the analysis, every number from the data, the reference style."""
import json
import os
import re
import tempfile
import unittest
import zipfile
import xml.dom.minidom

import support  # noqa: F401  (puts scripts/ on sys.path)
import ab_analyze as an
import build_deck as bd
from test_ab_analyze import HAVE_MPL, row, write_matrix
from test_ab_recommend import cells


def analysis(tmp, figures=False, dry=False, **cell_kw):
    mdir = write_matrix(os.path.join(tmp, "m"), cells(**cell_kw), repeats=10)
    if dry:
        cfg = json.load(open(os.path.join(mdir, "matrix_config.json")))
        cfg["dry"] = True
        json.dump(cfg, open(os.path.join(mdir, "matrix_config.json"), "w"))
    out = os.path.join(tmp, "a")
    an.run(mdir, out, figures=figures)
    return out


def slide_texts(path):
    z = zipfile.ZipFile(path)
    names = sorted((n for n in z.namelist() if re.match(r"ppt/slides/slide\d+\.xml$", n)), key=lambda n: int(re.findall(r"\d+", n)[0]))
    return [" ".join(re.findall(r"<a:t>([^<]*)</a:t>", z.read(n).decode("utf-8"))) for n in names]


class PackageTest(unittest.TestCase):
    def build(self, tmp, **kw):
        a = analysis(tmp, **kw)
        return bd.build(a, os.path.join(tmp, "deck", "d.pptx"))

    def test_every_part_is_well_formed_and_every_relationship_resolves(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = self.build(tmp, a={"S-06": lambda i: {"collisions_npc": 1, "collisions": 1}})
            z = zipfile.ZipFile(path)
            names = set(z.namelist())
            for n in names:
                if n.endswith((".xml", ".rels")):
                    xml.dom.minidom.parseString(z.read(n))
            for n in names:
                if not n.endswith(".rels"):
                    continue
                base = os.path.dirname(os.path.dirname(n))
                for target in re.findall(r'Target="([^"]+)"', z.read(n).decode("utf-8")):
                    full = os.path.normpath(os.path.join(base, target)).replace("\\", "/")
                    self.assertIn(full, names, "%s -> %s" % (n, target))
            ct = z.read("[Content_Types].xml").decode("utf-8")
            slides = [n for n in names if re.match(r"ppt/slides/slide\d+\.xml$", n)]
            for s in slides:
                self.assertIn('PartName="/%s"' % s, ct)
            pres = z.read("ppt/presentation.xml").decode("utf-8")
            self.assertEqual(pres.count("<p:sldId "), len(slides))
            self.assertIn('cx="9144000" cy="5143500"', pres)   # 16:9 like the reference deck

    def test_the_numbers_come_from_the_analysis(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = self.build(tmp, a={"S-06": lambda i: {"collisions_npc": 1, "collisions": 1} if i <= 8 else {}})
            texts = slide_texts(path)
            whole = " ".join(texts)
            self.assertIn("Our choice: D* Lite", whole)
            self.assertIn("8 / 0", whole)          # S-06 worker collisions A* / D* in the table
            self.assertIn("Confidence: medium", whole)   # no live check in this test
            self.assertIn("PASS", texts[[i for i, t in enumerate(texts) if "Course target" in t][0]])
            self.assertTrue(texts[-1].startswith("What could change the answer"))

    def test_a_dry_run_says_so_on_the_title_slide(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertIn("DRY RUN", slide_texts(self.build(tmp, dry=True))[0])

    def test_without_figures_there_are_no_figure_slides(self):
        with tempfile.TemporaryDirectory() as tmp:
            texts = slide_texts(self.build(tmp))
            self.assertEqual(len(texts), 7)
            self.assertFalse(any(t.startswith("How close did it get?") for t in texts))   # the figure slide title

    @unittest.skipUnless(HAVE_MPL, "matplotlib")
    def test_figures_are_embedded_one_per_slide(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = self.build(tmp, figures=True)
            z = zipfile.ZipFile(path)
            self.assertEqual(len([n for n in z.namelist() if n.startswith("ppt/media/")]), 4)
            self.assertEqual(len(slide_texts(path)), 11)

    def test_the_planning_card_says_how_much_less_planning_time_the_cheaper_planner_used(self):
        with tempfile.TemporaryDirectory() as tmp:
            fast, slow = (lambda i: {"plan_ms_total": 600}), (lambda i: {"plan_ms_total": 1000})
            texts = slide_texts(self.build(tmp, a={"S-04": fast, "S-06": fast}, d={"S-04": slow, "S-06": slow}))
            headline = texts[2]
            self.assertTrue(headline.startswith("The headline numbers"))
            self.assertIn("40% less planning time for A* than for D* Lite", headline)   # 1 - 600 / 1000
            self.assertNotIn("more planning time", headline)
        self.assertEqual(bd.planning_card({"astar_mean": 1234.0, "dstar_mean": 744.0}),
                         ("40%", "less planning time for D* Lite than for A*"))
        self.assertEqual(bd.planning_card({"astar_mean": 744.0, "dstar_mean": 1234.0})[0], "40%")
        self.assertEqual(bd.planning_card({})[0], "—")

    def test_collisions_in_both_planners_name_both_on_the_last_slide(self):
        with tempfile.TemporaryDirectory() as tmp:
            hit = lambda i: {"collisions_npc": 1, "collisions": 1}
            texts = slide_texts(self.build(tmp, a={"S-06": hit}, d={"S-06": hit}))
            last = texts[-1]
            self.assertTrue(last.startswith("What could change the answer"))
            self.assertIn("Worker collisions remain with both A* and D* Lite in S-06", last)

    def test_no_recommendation_yet(self):
        with tempfile.TemporaryDirectory() as tmp:
            a = analysis(tmp)
            data = json.load(open(os.path.join(a, "analysis.json")))
            data.pop("recommendation")
            json.dump(data, open(os.path.join(a, "analysis.json"), "w"))
            self.assertIn("Our choice: not decided yet", " ".join(slide_texts(bd.build(a, os.path.join(tmp, "d.pptx")))))


class StyleTest(unittest.TestCase):
    def test_the_template_is_the_reference_style_without_its_slides(self):
        t = bd.TEMPLATE_DIR
        theme = open(os.path.join(t, "theme1.xml"), encoding="utf-8").read()
        for colour in ("1B2A3A", "F28C28", "5B7C99", "F2F5F8"):
            self.assertIn(colour, theme)
        self.assertIn('typeface="Cambria"', theme)
        self.assertIn('typeface="Calibri"', theme)
        names = [re.findall(r'<p:cSld name="([^"]*)"', open(os.path.join(t, "slideLayout%d.xml" % i), encoding="utf-8").read())[0]
                 for i in range(1, 5)]
        self.assertEqual(names, ["DEFAULT", "TITLE", "CONTENT", "CLOSE"])
        for name in os.listdir(t):
            text = open(os.path.join(t, name), encoding="utf-8").read()
            self.assertNotIn("Dijkstra", text)   # none of the reference deck's content
        self.assertIn("<p:sldIdLst/>", open(os.path.join(t, "presentation.xml"), encoding="utf-8").read())

    def test_png_size(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = os.path.join(tmp, "x.png")
            with open(p, "wb") as f:
                f.write(b"\x89PNG\r\n\x1a\n" + b"\x00\x00\x00\rIHDR" + (900).to_bytes(4, "big") + (360).to_bytes(4, "big") + b"\x08\x02")
            self.assertEqual(bd.png_size(p), (900, 360))
            with open(p, "wb") as f:
                f.write(b"GIF89a" + b"\x00" * 30)
            with self.assertRaises(ValueError):
                bd.png_size(p)

    def test_long_text_is_clipped_at_a_word(self):
        self.assertEqual(bd.clip("short", 170), "short")
        out = bd.clip("Both planners share the perception code, so they affect both alike", 50)
        self.assertEqual(out, "Both planners share the perception code, so they…")
        self.assertLessEqual(len(out), 50)

    def test_text_is_escaped(self):
        s = bd.Slide("content")
        s.text(0, 0, 1, 1, [("A < B & C", 12, True, bd.NAVY, "l")])
        xml.dom.minidom.parseString(s.xml())
        self.assertIn("A &lt; B &amp; C", s.xml())


if __name__ == "__main__":
    unittest.main()
