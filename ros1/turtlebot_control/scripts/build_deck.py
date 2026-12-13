#!/usr/bin/env python3
"""The teacher deck (.pptx) from the milestone 3 analysis (ADR-025), regenerated after every campaign.

    python3 build_deck.py <analysis dir> --out <deck.pptx>

Reads `analysis.json` and `figures/*.png` written by ab_analyze.py, and writes a 16:9 deck in the style of the team's
`route_finding_benchmark.pptx`: its theme, slide master and layouts (TITLE, CONTENT, CLOSE) are in `deck_template/`
(styling only; none of its slides), the same palette (navy 1B2A3A, slate 5B7C99, orange F28C28, light F2F5F8), Cambria
titles and Calibri text, stat cards, a navy-header table and numbered slides. Every number on a slide comes from the
analysis; nothing is typed in. Python 3.8, standard library only (zipfile + XML), so it runs wherever the analysis runs.
"""
import argparse
import datetime
import json
import os
import struct
import sys
import zipfile
from typing import Any, Dict, List, Optional, Sequence, Tuple
from xml.sax.saxutils import escape

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)
import ab_recommend  # noqa: E402  (the pooled comparison the decision uses)

TEMPLATE_DIR = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "deck_template"))
EMU = 914400  # per inch
W, H = 9144000, 5143500
NAVY, SLATE, ORANGE, GREEN, RED, LIGHT, GREY, LINE = "1B2A3A", "5B7C99", "F28C28", "2E9E83", "C0574B", "F2F5F8", "8FA3B5", "D5DCE3"
LAYOUT = {"title": 2, "content": 3, "close": 4}
LABEL = {"astar": "A*", "dstar": "D* Lite"}
NS = ('xmlns:a="http://schemas.openxmlformats.org/drawingml/2006/main" '
      'xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships" '
      'xmlns:p="http://schemas.openxmlformats.org/presentationml/2006/main"')
REL = "http://schemas.openxmlformats.org/officeDocument/2006/relationships"
CT_SLIDE = "application/vnd.openxmlformats-officedocument.presentationml.slide+xml"


def inch(x: float) -> int:
    return int(round(x * EMU))


def png_size(path: str) -> Tuple[int, int]:
    with open(path, "rb") as f:
        head = f.read(24)
    if head[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("%s is not a PNG" % path)
    return struct.unpack(">II", head[16:24])


# ---------------- shapes ----------------

class Slide:
    def __init__(self, layout: str) -> None:
        self.layout = LAYOUT[layout]
        self.shapes = []  # type: List[str]
        self.images = []  # type: List[str]
        self._id = 1

    def nid(self) -> int:
        self._id += 1
        return self._id

    def text(self, x: float, y: float, w: float, h: float, paras: Sequence[Any], anchor: str = "t", title: bool = False) -> None:
        """paras: a list of (text, size_pt, bold, colour hex, align) or a str."""
        ps = []
        for para in paras:
            if isinstance(para, str):
                para = (para, 14, False, NAVY, "l")
            t, size, bold, colour, align = (list(para) + [14, False, NAVY, "l"][len(para) - 1:])[:5]
            font = '<a:latin typeface="+mj-lt"/>' if title else ""
            ps.append('<a:p><a:pPr algn="%s" indent="0" marL="0"><a:buNone/></a:pPr><a:r><a:rPr lang="en-US" sz="%d"%s dirty="0">'
                      '<a:solidFill><a:srgbClr val="%s"/></a:solidFill>%s</a:rPr><a:t>%s</a:t></a:r></a:p>' % (
                          align, int(size * 100), ' b="1"' if bold else "", colour, font, escape(str(t))))
        i = self.nid()
        self.shapes.append(
            '<p:sp><p:nvSpPr><p:cNvPr id="%d" name="Text %d"/><p:cNvSpPr txBox="1"/><p:nvPr/></p:nvSpPr><p:spPr><a:xfrm>'
            '<a:off x="%d" y="%d"/><a:ext cx="%d" cy="%d"/></a:xfrm><a:prstGeom prst="rect"><a:avLst/></a:prstGeom><a:noFill/>'
            '</p:spPr><p:txBody><a:bodyPr wrap="square" lIns="0" tIns="0" rIns="0" bIns="0" rtlCol="0" anchor="%s"><a:normAutofit/>'
            '</a:bodyPr><a:lstStyle/>%s</p:txBody></p:sp>' % (i, i, inch(x), inch(y), inch(w), inch(h), anchor, "".join(ps)))

    def box(self, x: float, y: float, w: float, h: float, fill: str, shape: str = "roundRect", adj: int = 9524) -> None:
        i = self.nid()
        av = '<a:gd name="adj" fmla="val %d"/>' % adj if shape == "roundRect" else ""
        self.shapes.append(
            '<p:sp><p:nvSpPr><p:cNvPr id="%d" name="Shape %d"/><p:cNvSpPr/><p:nvPr/></p:nvSpPr><p:spPr><a:xfrm><a:off x="%d" y="%d"/>'
            '<a:ext cx="%d" cy="%d"/></a:xfrm><a:prstGeom prst="%s"><a:avLst>%s</a:avLst></a:prstGeom><a:solidFill><a:srgbClr val="%s"/>'
            '</a:solidFill><a:ln><a:noFill/></a:ln></p:spPr></p:sp>' % (i, i, inch(x), inch(y), inch(w), inch(h), shape, av, fill))

    def picture(self, path: str, x: float, y: float, w: float) -> float:
        """Adds a PNG `w` inches wide; returns its height in inches."""
        pw, ph = png_size(path)
        h = w * ph / float(pw)
        self.images.append(path)
        rid = "rId%d" % (len(self.images) + 1)
        i = self.nid()
        self.shapes.append(
            '<p:pic><p:nvPicPr><p:cNvPr id="%d" name="Figure %d" descr="%s"/><p:cNvPicPr><a:picLocks noChangeAspect="1"/></p:cNvPicPr>'
            '<p:nvPr/></p:nvPicPr><p:blipFill><a:blip r:embed="%s"/><a:stretch><a:fillRect/></a:stretch></p:blipFill><p:spPr>'
            '<a:xfrm><a:off x="%d" y="%d"/><a:ext cx="%d" cy="%d"/></a:xfrm><a:prstGeom prst="rect"><a:avLst/></a:prstGeom></p:spPr>'
            '</p:pic>' % (i, i, escape(os.path.basename(path)), rid, inch(x), inch(y), inch(w), inch(h)))
        return h

    def table(self, x: float, y: float, widths: Sequence[float], rows: Sequence[Sequence[str]], size: float = 10,
              row_h: float = 0.27, colours: Optional[Dict[Tuple[int, int], str]] = None) -> None:
        """First row is the header (navy, white bold), then rows striped white / light. colours: {(r, c): text hex}."""
        colours = colours or {}
        grid = "".join('<a:gridCol w="%d"/>' % inch(wd) for wd in widths)
        border = "".join('<a:%s w="6350"><a:solidFill><a:srgbClr val="%s"/></a:solidFill></a:%s>' % (s, LINE, s)
                         for s in ("lnL", "lnR", "lnT", "lnB"))
        trs = []
        for r, cells in enumerate(rows):
            tcs = []
            for c, val in enumerate(cells):
                head = r == 0
                fill = NAVY if head else (LIGHT if r % 2 == 0 else "FFFFFF")
                colour = "FFFFFF" if head else colours.get((r, c), NAVY)
                tcs.append('<a:tc><a:txBody><a:bodyPr/><a:lstStyle/><a:p><a:pPr algn="%s"/><a:r><a:rPr lang="en-US" sz="%d"%s dirty="0">'
                           '<a:solidFill><a:srgbClr val="%s"/></a:solidFill></a:rPr><a:t>%s</a:t></a:r></a:p></a:txBody>'
                           '<a:tcPr marL="64008" marR="64008" marT="0" marB="0" anchor="ctr">%s<a:solidFill><a:srgbClr val="%s"/>'
                           '</a:solidFill></a:tcPr></a:tc>' % (
                               "l" if c == 0 else "ctr", int(size * 100), ' b="1"' if (head or c == 0) else "", colour,
                               escape(str(val)), border, fill))
            trs.append('<a:tr h="%d">%s</a:tr>' % (inch(row_h), "".join(tcs)))
        i = self.nid()
        self.shapes.append(
            '<p:graphicFrame><p:nvGraphicFramePr><p:cNvPr id="%d" name="Table %d"/><p:cNvGraphicFramePr><a:graphicFrameLocks noGrp="1"/>'
            '</p:cNvGraphicFramePr><p:nvPr/></p:nvGraphicFramePr><p:xfrm><a:off x="%d" y="%d"/><a:ext cx="%d" cy="%d"/></p:xfrm>'
            '<a:graphic><a:graphicData uri="http://schemas.openxmlformats.org/drawingml/2006/table"><a:tbl><a:tblPr/>'
            '<a:tblGrid>%s</a:tblGrid>%s</a:tbl></a:graphicData></a:graphic></p:graphicFrame>' % (
                i, i, inch(x), inch(y), inch(sum(widths)), inch(row_h * len(rows)), grid, "".join(trs)))

    def number(self, n: int, colour: str = SLATE) -> None:
        i = self.nid()
        self.shapes.append(
            '<p:sp><p:nvSpPr><p:cNvPr id="%d" name="Slide Number %d"/><p:cNvSpPr txBox="1"/><p:nvPr/></p:nvSpPr><p:spPr><a:xfrm>'
            '<a:off x="8229600" y="4754880"/><a:ext cx="457200" cy="274320"/></a:xfrm><a:prstGeom prst="rect"><a:avLst/></a:prstGeom>'
            '</p:spPr><p:txBody><a:bodyPr lIns="0" tIns="0" rIns="0" bIns="0"/><a:lstStyle/><a:p><a:pPr algn="r"/><a:r>'
            '<a:rPr lang="en-US" sz="1000" dirty="0"><a:solidFill><a:srgbClr val="%s"/></a:solidFill></a:rPr><a:t>%d</a:t></a:r>'
            '</a:p></p:txBody></p:sp>' % (i, i, colour, n))

    def title(self, text: str, dark: bool = False) -> None:
        self.text(0.5, 0.35, 9.0, 0.8, [(text, 30 if len(text) < 44 else 24, True, "FFFFFF" if dark else NAVY, "l")],
                  anchor="ctr", title=True)

    def xml(self) -> str:
        return ('<?xml version="1.0" encoding="UTF-8" standalone="yes"?><p:sld %s><p:cSld><p:spTree><p:nvGrpSpPr><p:cNvPr id="1" name=""/>'
                '<p:cNvGrpSpPr/><p:nvPr/></p:nvGrpSpPr><p:grpSpPr><a:xfrm><a:off x="0" y="0"/><a:ext cx="0" cy="0"/><a:chOff x="0" y="0"/>'
                '<a:chExt cx="0" cy="0"/></a:xfrm></p:grpSpPr>%s</p:spTree></p:cSld><p:clrMapOvr><a:masterClrMapping/></p:clrMapOvr>'
                '</p:sld>' % (NS, "".join(self.shapes)))

    def rels(self) -> str:
        r = ['<Relationship Id="rId1" Type="%s/slideLayout" Target="../slideLayouts/slideLayout%d.xml"/>' % (REL, self.layout)]
        for k, _ in enumerate(self.images):
            r.append('<Relationship Id="rId%d" Type="%s/image" Target="../media/%s"/>' % (k + 2, REL, self.media_names[k]))
        return ('<?xml version="1.0" encoding="UTF-8" standalone="yes"?><Relationships '
                'xmlns="http://schemas.openxmlformats.org/package/2006/relationships">%s</Relationships>' % "".join(r))


# ---------------- the package ----------------

def _template(name: str) -> str:
    with open(os.path.join(TEMPLATE_DIR, name), "r", encoding="utf-8") as f:
        return f.read()


def write_pptx(slides: Sequence[Slide], out: str, title: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(out)) or ".", exist_ok=True)
    media = []  # type: List[Tuple[str, str]]
    for s in slides:
        s.media_names = []
        for path in s.images:
            name = "image%d.png" % (len(media) + 1)
            media.append((name, path))
            s.media_names.append(name)
    n = len(slides)
    ov = ['<Override PartName="/ppt/presentation.xml" ContentType="application/vnd.openxmlformats-officedocument.presentationml.presentation.main+xml"/>',
          '<Override PartName="/ppt/slideMasters/slideMaster1.xml" ContentType="application/vnd.openxmlformats-officedocument.presentationml.slideMaster+xml"/>',
          '<Override PartName="/ppt/theme/theme1.xml" ContentType="application/vnd.openxmlformats-officedocument.theme+xml"/>',
          '<Override PartName="/ppt/presProps.xml" ContentType="application/vnd.openxmlformats-officedocument.presentationml.presProps+xml"/>',
          '<Override PartName="/ppt/viewProps.xml" ContentType="application/vnd.openxmlformats-officedocument.presentationml.viewProps+xml"/>',
          '<Override PartName="/ppt/tableStyles.xml" ContentType="application/vnd.openxmlformats-officedocument.presentationml.tableStyles+xml"/>',
          '<Override PartName="/docProps/core.xml" ContentType="application/vnd.openxmlformats-package.core-properties+xml"/>',
          '<Override PartName="/docProps/app.xml" ContentType="application/vnd.openxmlformats-officedocument.extended-properties+xml"/>']
    ov += ['<Override PartName="/ppt/slideLayouts/slideLayout%d.xml" ContentType="application/vnd.openxmlformats-officedocument.presentationml.slideLayout+xml"/>' % i
           for i in range(1, 5)]
    ov += ['<Override PartName="/ppt/slides/slide%d.xml" ContentType="%s"/>' % (i, CT_SLIDE) for i in range(1, n + 1)]
    ct = ('<?xml version="1.0" encoding="UTF-8" standalone="yes"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
          '<Default Extension="xml" ContentType="application/xml"/><Default Extension="rels" '
          'ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="png" ContentType="image/png"/>%s</Types>'
          % "".join(ov))
    root_rels = ('<?xml version="1.0" encoding="UTF-8" standalone="yes"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
                 '<Relationship Id="rId1" Type="%s/officeDocument" Target="ppt/presentation.xml"/>'
                 '<Relationship Id="rId2" Type="http://schemas.openxmlformats.org/package/2006/relationships/metadata/core-properties" Target="docProps/core.xml"/>'
                 '<Relationship Id="rId3" Type="%s/extended-properties" Target="docProps/app.xml"/></Relationships>' % (REL, REL))
    pres_rels = ['<Relationship Id="rId1" Type="%s/slideMaster" Target="slideMasters/slideMaster1.xml"/>' % REL]
    pres_rels += ['<Relationship Id="rId%d" Type="%s/slide" Target="slides/slide%d.xml"/>' % (i + 1, REL, i) for i in range(1, n + 1)]
    for k, (typ, target) in enumerate((("presProps", "presProps.xml"), ("viewProps", "viewProps.xml"), ("theme", "theme/theme1.xml"),
                                       ("tableStyles", "tableStyles.xml"))):
        pres_rels.append('<Relationship Id="rId%d" Type="%s/%s" Target="%s"/>' % (n + 2 + k, REL, typ, target))
    pres = _template("presentation.xml").replace(
        "<p:sldIdLst/>", "<p:sldIdLst>%s</p:sldIdLst>" % "".join('<p:sldId id="%d" r:id="rId%d"/>' % (255 + i, i + 1) for i in range(1, n + 1)))
    now = datetime.datetime.utcnow().strftime("%Y-%m-%dT%H:%M:%SZ")
    core = ('<?xml version="1.0" encoding="UTF-8" standalone="yes"?><cp:coreProperties '
            'xmlns:cp="http://schemas.openxmlformats.org/package/2006/metadata/core-properties" xmlns:dc="http://purl.org/dc/elements/1.1/" '
            'xmlns:dcterms="http://purl.org/dc/terms/" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"><dc:title>%s</dc:title>'
            '<dc:creator>build_deck.py</dc:creator><dcterms:created xsi:type="dcterms:W3CDTF">%s</dcterms:created>'
            '<dcterms:modified xsi:type="dcterms:W3CDTF">%s</dcterms:modified></cp:coreProperties>' % (escape(title), now, now))
    app = ('<?xml version="1.0" encoding="UTF-8" standalone="yes"?><Properties xmlns="http://schemas.openxmlformats.org/officeDocument/2006/extended-properties">'
           '<Application>build_deck.py</Application><Slides>%d</Slides></Properties>' % n)
    tmp = out + ".tmp"
    with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", ct)
        z.writestr("_rels/.rels", root_rels)
        z.writestr("docProps/core.xml", core)
        z.writestr("docProps/app.xml", app)
        z.writestr("ppt/presentation.xml", pres)
        z.writestr("ppt/_rels/presentation.xml.rels",
                   '<?xml version="1.0" encoding="UTF-8" standalone="yes"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">%s</Relationships>'
                   % "".join(pres_rels))
        for name in ("presProps.xml", "viewProps.xml", "tableStyles.xml"):
            z.writestr("ppt/" + name, _template(name))
        z.writestr("ppt/theme/theme1.xml", _template("theme1.xml"))
        z.writestr("ppt/slideMasters/slideMaster1.xml", _template("slideMaster1.xml"))
        z.writestr("ppt/slideMasters/_rels/slideMaster1.xml.rels", _template("slideMaster1.xml.rels"))
        for i in range(1, 5):
            z.writestr("ppt/slideLayouts/slideLayout%d.xml" % i, _template("slideLayout%d.xml" % i))
            z.writestr("ppt/slideLayouts/_rels/slideLayout%d.xml.rels" % i, _template("slideLayout%d.xml.rels" % i))
        for i, s in enumerate(slides, 1):
            z.writestr("ppt/slides/slide%d.xml" % i, s.xml())
            z.writestr("ppt/slides/_rels/slide%d.xml.rels" % i, s.rels())
        for name, path in media:
            z.write(path, "ppt/media/" + name)
    os.replace(tmp, out)


# ---------------- the content ----------------

def pct(v: Optional[float]) -> str:
    return "—" if v is None else "%.0f%%" % (100 * v)


def num(v: Optional[float], d: int = 2) -> str:
    return "—" if v is None else "%.*f" % (d, v)


def clip(text: str, n: int) -> str:
    """text, or its first words up to n characters with an ellipsis: never a word cut in half."""
    if len(text) <= n:
        return text
    return text[:n - 1].rsplit(" ", 1)[0].rstrip(" ,;:") + "…"


def pooled(analysis: Dict[str, Any], key: str) -> Dict[str, Any]:
    return ab_recommend.pool_of(analysis)[1].get("metrics", {}).get(key, {})


def planning_card(plan: Dict[str, Any]) -> Tuple[str, str]:
    """(big, small) for the planning stat card: how much less planning time the cheaper planner used, in % of the other."""
    a, d = plan.get("astar_mean"), plan.get("dstar_mean")
    if not a or not d:
        return "—", "planning time per run (no data)"
    if a == d:
        return "0%", "difference in planning time between A* and D* Lite"
    low, high = (LABEL["astar"], LABEL["dstar"]) if a < d else (LABEL["dstar"], LABEL["astar"])
    return "%.0f%%" % (100.0 * (1.0 - min(a, d) / max(a, d))), "less planning time for %s than for %s" % (low, high)


def build_slides(analysis: Dict[str, Any], analysis_dir: str, team: str) -> List[Slide]:
    rec = analysis.get("recommendation") or {}
    cfg = analysis.get("config", {})
    stats = analysis.get("stats", {})
    dynamic = [sc for sc in stats if sc != "S-00c"]
    figs = os.path.join(analysis_dir, "figures")
    slides = []  # type: List[Slide]
    date = str(cfg.get("created") or "")[:10]

    # 1. title
    s = Slide("title")
    s.text(0.6, 1.3, 5.4, 1.9, [("A* or D* Lite around moving people?", 36, True, "FFFFFF", "l")], title=True)
    s.text(0.6, 3.4, 5.2, 0.9, [("How our warehouse robot copes with workers who cross, come towards it and stop", 16, False, LIGHT, "l")])
    s.text(0.6, 4.75, 5.5, 0.3, [("%s  |  Milestone M3  |  %s%s" % (team, date, "  |  DRY RUN, NOT EVIDENCE" if cfg.get("dry") else ""),
                                  12, False, GREY, "l")], anchor="ctr")
    for gx in range(5):   # the grid of the reference title slide, with an orange route through it
        for gy in range(5):
            on = (gy == 4 - gx) or (gy == 3 - gx and gx < 3)
            s.box(6.45 + gx * 0.62, 1.15 + gy * 0.62, 0.52, 0.52, ORANGE if on else "2C3E50", adj=14286)
    slides.append(s)

    # 2. how we tested
    s = Slide("content")
    s.title("How we tested both planners")
    n_runs = sum(st["counted"] for by in stats.values() for st in by.values())
    cards = [("A", "%d warehouse situations" % len(dynamic),
              "Workers cross the aisle, walk towards the robot, stop in its way, stand at a shelf, and several at once. "
              "They walk in from behind racks, as real people do."),
             ("B", "A fair race",
              "Each run is repeated with the same random seed for both planners, so both meet exactly the same worker timing. "
              "Only runs where a worker came within 1.5 m count."),
             ("C", "What we measured",
              "Did the robot reach the goal? Did it touch a worker? How close did it get? How long did it take? How much planning?")]
    for k, (letter, head, body) in enumerate(cards):
        x = 0.5 + k * 3.05
        s.box(x, 1.35, 2.85, 3.0, LIGHT)
        s.box(x + 0.2, 1.55, 0.5, 0.5, ORANGE, shape="ellipse")
        s.text(x + 0.2, 1.55, 0.5, 0.5, [(letter, 16, True, "FFFFFF", "ctr")], anchor="ctr")
        s.text(x + 0.2, 2.2, 2.45, 0.5, [(head, 16, True, NAVY, "l")], title=True)
        s.text(x + 0.2, 2.75, 2.45, 1.5, [(body, 12, False, NAVY, "l")])
    s.text(0.5, 4.55, 7.6, 0.3, [("%d counted runs, %s per situation and planner, simulated in Unity with ROS 1." % (
        n_runs, cfg.get("repeats")), 11, False, SLATE, "l")])
    s.number(2)
    slides.append(s)

    # 3. headline numbers
    s = Slide("content")
    s.title("The headline numbers")
    pool_name, pool = ab_recommend.pool_of(analysis)
    plan_key = ab_recommend.planning_key(pool.get("metrics", {}))
    succ, safe, plan, gap = (pooled(analysis, k) for k in ("success", "no_worker_collision", plan_key, "npc_min_gap_m"))
    stat_cards = [
        ("%s / %s" % (pct(succ.get("astar_rate")), pct(succ.get("dstar_rate"))), "of runs reached the goal (A* / D* Lite)"),
        ("%s / %s" % (pct(safe.get("astar_rate")), pct(safe.get("dstar_rate"))), "of runs without touching a worker"),
        ("%s / %s m" % (num(gap.get("astar_mean")), num(gap.get("dstar_mean"))), "average closest distance to a worker"),
        planning_card(plan),
    ]
    for k, (big, small) in enumerate(stat_cards):
        x, y = 0.5 + (k % 2) * 4.2, 1.35 + (k // 2) * 1.55
        s.box(x, y, 4.0, 1.35, LIGHT)
        s.text(x + 0.2, y, 2.3, 1.35, [(big, 28 if len(big) <= 9 else 22, True, NAVY, "l")], anchor="ctr", title=True)
        s.text(x + 2.55, y, 1.35, 1.35, [(small, 12, False, NAVY, "l")], anchor="ctr")
    s.text(0.5, 4.55, 7.6, 0.3, [("Paired over %d runs in the %s situations%s." % (
        succ.get("n") or 0, "core" if pool_name == "core" else "dynamic",
        "; planning time is CPU time of the planner" if plan_key == "plan_cpu_ms_total" else ""), 11, False, SLATE, "l")])
    s.number(3)
    slides.append(s)

    # 4. table
    s = Slide("content")
    s.title("Results per situation")
    rows = [["Situation", "Reached goal A* / D*", "Touched a worker A* / D*", "Closest gap (m) A* / D*", "Time vs empty A* / D*"]]
    colours = {}
    for r, sc in enumerate(stats, 1):
        a, d = stats[sc]["astar"], stats[sc]["dstar"]
        rows.append([sc, "%s / %s" % (pct(a["success_rate"]), pct(d["success_rate"])),
                     "%d / %d" % (a["collisions_npc"], d["collisions_npc"]),
                     "%s / %s" % (num(a["gap_median"]), num(d["gap_median"])),
                     "%s / %s" % (num(a.get("time_rel_control")), num(d.get("time_rel_control")))])
        if a["collisions_npc"] or d["collisions_npc"]:
            colours[(r, 2)] = RED
    size = 10 if len(rows) <= 12 else 8
    s.table(0.5, 1.2, [1.2, 1.75, 1.85, 1.75, 1.65], rows, size=size, row_h=min(0.27, 3.3 / len(rows)), colours=colours)
    s.text(0.5, 4.75, 7.6, 0.25, [("Median gap; time is the median time to the goal divided by the empty route (S-00c).", 9, False, SLATE, "l")])
    s.number(4)
    slides.append(s)

    # 5 to 8. one figure per slide, full width
    for title, name, note in (
            ("Did the robot touch a worker?", "worker_collisions.png", "Contacts with a worker reported by Unity, all counted runs."),
            ("How close did it get?", "worker_gap.png", "One dot per run: gap between the robot's footprint and the worker. Red line: 0.15 m."),
            ("How much longer than an empty aisle?", "time_rel.png", "Median time to the goal divided by the empty route (S-00c). Red line: 1.3x."),
            ("How much planning work?", "planning_time.png", "Mean planning time per run (wall clock of the planner).")):
        path = os.path.join(figs, name)
        if not os.path.exists(path):
            continue
        s = Slide("content")
        s.title(title)
        s.picture(path, 0.5, 1.2, 8.4)
        s.text(0.5, 4.75, 7.6, 0.25, [(note, 10, False, SLATE, "l")])
        s.number(len(slides) + 1)
        slides.append(s)

    # 7. course target and rules
    s = Slide("content")
    s.title("Course target and our safety rules")
    s04 = analysis.get("s04_target") or {}
    for k, pl in enumerate(("astar", "dstar")):
        t = s04.get(pl) or {}
        ok = t.get("pass")
        x = 0.5 + k * 4.2
        s.box(x, 1.3, 4.0, 1.2, LIGHT)
        s.text(x + 0.2, 1.35, 1.6, 1.1, [("PASS" if ok else ("FAIL" if ok is False else "—"), 26, True, GREEN if ok else RED, "l")],
               anchor="ctr", title=True)
        s.text(x + 1.8, 1.35, 2.1, 1.1, [("%s, crossing worker (S-04)" % LABEL[pl], 12, True, NAVY, "l"),
                                         (t.get("text", "not measured"), 10, False, NAVY, "l")], anchor="ctr")
    ac = rec.get("approach_c") or {}
    winner = rec.get("planner")
    lines = [("Course target: at least 85 % of S-04 runs reach the goal, at most 1 collision in 20 runs.", 11, False, SLATE, "l")]
    if winner:
        if ac.get("core"):
            lines.append(("Where %s still breaks one of our safety rules, so approach C (slow down, stop and yield) is needed:" % LABEL[winner],
                          13, True, NAVY, "l"))
            for sc in ac["core"][:5]:
                lines.append((clip("%s: %s" % (sc, "; ".join(ac["flags"][sc])), 110), 11, False, NAVY, "l"))
        else:
            lines.append(("%s breaks none of our safety rules in the core situations: approach C is not needed there." % LABEL[winner],
                          13, True, NAVY, "l"))
        if ac.get("stress"):
            lines.append(("Hard cases (reported, not gated): %s." % ", ".join(ac["stress"]), 11, False, SLATE, "l"))
    lines.append(("Rule thresholds are a draft until approved.", 10, False, GREY, "l"))
    s.text(0.5, 2.75, 8.4, 2.0, lines)
    s.number(len(slides) + 1)
    slides.append(s)

    # 8. the choice
    s = Slide("close")
    s.title("Our choice: %s" % (LABEL.get(winner, "not decided yet") if winner else "not decided yet"), dark=True)
    points = []
    if winner:
        points.append(("Why", "Decided by %s%s." % (rec.get("decided_by", ""), "" if rec.get("p") is None else " (p %s)" % (
            "< 0.001" if rec["p"] < 0.001 else "%.3f" % rec["p"]))))
        why_not = [r.split(":")[0] for r in rec.get("confidence_reasons", [])]
        points.append(("How sure", "Confidence: %s.%s" % (rec.get("confidence"), (" Lowered by: " + "; ".join(why_not) + ".") if why_not else "")))
        ev = [e for e in rec.get("evidence", []) if "worker collision" in e or "Reached" in e][:1]
        points.append(("Evidence", clip(ev[0] if ev else (rec.get("evidence") or [""])[0], 160)))
    else:
        points.append(("Status", rec.get("summary") or "Run run_all.bat to get the data."))
    for k, (head, body) in enumerate(points):
        y = 1.35 + k * 1.05
        s.box(0.5, y + 0.1, 0.6, 0.6, ORANGE, shape="ellipse")
        s.text(0.5, y + 0.1, 0.6, 0.6, [(str(k + 1), 16, True, "FFFFFF", "ctr")], anchor="ctr")
        s.text(1.35, y, 7.4, 0.85, [(head, 18, True, "FFFFFF", "l"), (body, 12, False, "FFFFFF", "l")], anchor="ctr")
    s.number(len(slides) + 1, GREY)
    slides.append(s)

    # 9. what could change it
    s = Slide("close")
    s.title("What could change the answer", dark=True)
    items = (rec.get("could_change") or ["Nothing yet: no data."])[:5]
    s.text(0.6, 1.3, 8.2, 3.3, [("•  " + clip(it, 170), 13, False, "FFFFFF", "l") for it in items])
    s.text(0.6, 4.7, 7.5, 0.3, [("Simulation in Unity; every number regenerates from the latest run (run_all.bat).", 11, False, GREY, "l")])
    s.number(len(slides) + 1, GREY)
    slides.append(s)
    return slides


def build(analysis_dir: str, out: str, team: str = "Team 6") -> str:
    with open(os.path.join(analysis_dir, "analysis.json"), "r", encoding="utf-8") as f:
        analysis = json.load(f)
    slides = build_slides(analysis, analysis_dir, team)
    write_pptx(slides, out, "Milestone 3: A* or D* Lite")
    return out


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="Build the teacher deck from a milestone 3 analysis (ADR-025)")
    p.add_argument("analysis_dir")
    p.add_argument("--out", required=True)
    p.add_argument("--team", default="Team 6")
    a = p.parse_args(argv)
    print("Deck: %s" % build(a.analysis_dir, a.out, a.team))
    return 0


if __name__ == "__main__":
    sys.exit(main())
