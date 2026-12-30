"""Dark flat theme for the GUI: near-black, green accent, large clear type.

apply(root) must run before the widgets are created (the Tk option database
only affects new widgets). Colours and font families used elsewhere in the
code come from here (SANS / MONO for font tuples).
"""
import tkinter.font as tkfont
from tkinter import ttk, PhotoImage

BG = "#101413"            # window background
PANEL = "#171d1b"         # tabs, raised areas
FIELD = "#1f2724"         # entry / text fields
BTN = "#26302c"           # buttons
BTN_ACTIVE = "#31403a"    # hover
SEL = "#2e8b57"           # selection, selected tab, pressed
BORDER = "#2c3632"
FG = "#eef2f0"
FG_DIM = "#a9b5b0"        # secondary text (still readable)
ACCENT = "#4ade80"        # bright green (ok / lock, headings)
WARN = "#fbbf24"          # amber
ERR = "#f87171"           # red
INFO = "#7dd3fc"          # light blue (sent commands, markers)
DISABLED = "#66736e"
SLIDER = ACCENT           # slider knob
TRACK = "#34413c"         # slider track

SANS = "TkDefaultFont"    # replaced in apply() by an installed family
MONO = "TkFixedFont"
SIZE = 11

_imgs = []                # keep PhotoImages alive


def _pick(root, wanted):
    have = set(tkfont.families(root))
    for f in wanted:
        if f in have:
            return f
    return None


def _hex(c):
    return tuple(int(c[i:i + 2], 16) for i in (1, 3, 5))


def _mix(a, b, t):
    """Colour a blended over b with coverage t (0..1) as #rrggbb."""
    a, b = _hex(a), _hex(b)
    return "#%02x%02x%02x" % tuple(round(x * t + y * (1 - t)) for x, y in zip(a, b))


def _disc(root, d, fill, ring, bg):
    """Anti-aliased filled circle (diameter d) with a 2 px ring, blended on bg."""
    img = PhotoImage(master=root, width=d, height=d)
    r = d / 2
    for y in range(d):
        row = []
        for x in range(d):
            # 4x4 supersampling for the edges
            cov = inner = 0
            for sy in range(4):
                for sx in range(4):
                    dx = x + (sx + 0.5) / 4 - r
                    dy = y + (sy + 0.5) / 4 - r
                    dist = (dx * dx + dy * dy) ** 0.5
                    if dist <= r - 0.5:
                        cov += 1
                        if dist <= r - 2.5:
                            inner += 1
            cov /= 16
            inner /= 16
            col = _mix(fill, ring, inner / cov) if cov else bg
            row.append(_mix(col, bg, cov) if cov else bg)
        img.put("{" + " ".join(row) + "}", to=(0, y))
    _imgs.append(img)
    return img


def _track(root, length, thick, colour, bg, horizontal):
    """Rounded bar 'thick' px wide, centred in a box 'length' x 'thick+?'."""
    w, h = (length, 20) if horizontal else (20, length)
    img = PhotoImage(master=root, width=w, height=h)
    r = thick / 2
    for y in range(h):
        row = []
        for x in range(w):
            u, v = (x, y) if horizontal else (y, x)
            span = w if horizontal else h
            cv = (20 - 1) / 2
            # distance from the bar's centre line, with round caps
            cu = min(max(u + 0.5, r), span - r)
            dist = ((u + 0.5 - cu) ** 2 + (v + 0.5 - cv - 0.5) ** 2) ** 0.5
            cov = max(0.0, min(1.0, r - dist + 0.5))
            row.append(_mix(colour, bg, cov))
        img.put("{" + " ".join(row) + "}", to=(0, y))
    _imgs.append(img)
    return img


def _render(root, w, h, layers, bg):
    """Supersampled (4x4) image; layers = [(colour, inside(x, y)), ...] painted in order."""
    img = PhotoImage(master=root, width=w, height=h)
    rgb = [(_hex(c), f) for c, f in layers]
    b = _hex(bg)
    for y in range(h):
        row = []
        for x in range(w):
            acc = [0, 0, 0]
            for sy in range(4):
                for sx in range(4):
                    px, py = x + (sx + 0.5) / 4, y + (sy + 0.5) / 4
                    col = b
                    for c, f in rgb:
                        if f(px, py):
                            col = c
                    acc[0] += col[0]; acc[1] += col[1]; acc[2] += col[2]
            row.append("#%02x%02x%02x" % tuple(round(a / 16) for a in acc))
        img.put("{" + " ".join(row) + "}", to=(0, y))
    _imgs.append(img)
    return img


def _rrect(x0, y0, x1, y1, r):
    def f(x, y):
        if not (x0 <= x <= x1 and y0 <= y <= y1):
            return False
        cx = min(max(x, x0 + r), x1 - r)
        cy = min(max(y, y0 + r), y1 - r)
        return (x - cx) ** 2 + (y - cy) ** 2 <= r * r
    return f


def _circle(cx, cy, r):
    return lambda x, y: (x - cx) ** 2 + (y - cy) ** 2 <= r * r


def _seg(ax, ay, bx, by, w):
    """Thick line segment (for the check mark)."""
    def f(x, y):
        dx, dy = bx - ax, by - ay
        t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)))
        return (x - ax - t * dx) ** 2 + (y - ay - t * dy) ** 2 <= (w / 2) ** 2
    return f


def _indicators(root, s):
    n = 18
    box_off = _render(root, n, n, [(FG_DIM, _rrect(1, 1, n - 1, n - 1, 4)),
                                   (FIELD, _rrect(2.5, 2.5, n - 2.5, n - 2.5, 3))], BG)
    box_hov = _render(root, n, n, [(ACCENT, _rrect(1, 1, n - 1, n - 1, 4)),
                                   (FIELD, _rrect(2.5, 2.5, n - 2.5, n - 2.5, 3))], BG)
    tick = [(SEL, _rrect(1, 1, n - 1, n - 1, 4)),
            ("#ffffff", _seg(4.5, 9.5, 7.5, 12.5, 2.4)), ("#ffffff", _seg(7.5, 12.5, 13.5, 5.5, 2.4))]
    box_on = _render(root, n, n, tick, BG)
    box_on_hov = _render(root, n, n, [("#38a869", tick[0][1])] + tick[1:], BG)
    box_dis = _render(root, n, n, [(BORDER, _rrect(1, 1, n - 1, n - 1, 4)),
                                   (PANEL, _rrect(2.5, 2.5, n - 2.5, n - 2.5, 3))], BG)
    c = n / 2
    rad_off = _render(root, n, n, [(FG_DIM, _circle(c, c, 8)), (FIELD, _circle(c, c, 6.5))], BG)
    rad_hov = _render(root, n, n, [(ACCENT, _circle(c, c, 8)), (FIELD, _circle(c, c, 6.5))], BG)
    rad_on = _render(root, n, n, [(SEL, _circle(c, c, 8)), ("#ffffff", _circle(c, c, 3.5))], BG)
    rad_dis = _render(root, n, n, [(BORDER, _circle(c, c, 8)), (PANEL, _circle(c, c, 6.5))], BG)
    try:
        s.element_create("Flat.Checkbutton.indicator", "image", box_off,
                         ("disabled", box_dis), ("selected", "active", box_on_hov), ("selected", box_on),
                         ("active", box_hov), width=n + 8, sticky="w")
        s.element_create("Flat.Radiobutton.indicator", "image", rad_off,
                         ("disabled", rad_dis), ("selected", rad_on), ("active", rad_hov),
                         width=n + 8, sticky="w")
    except Exception:
        pass
    for w, ind in (("TCheckbutton", "Flat.Checkbutton.indicator"), ("TRadiobutton", "Flat.Radiobutton.indicator")):
        s.layout(w, [(w.replace("T", "", 1) + ".padding", {"sticky": "nswe", "children": [
            (ind, {"side": "left", "sticky": ""}),
            (w.replace("T", "", 1) + ".label", {"side": "left", "sticky": "nswe"})]})])


def apply(root):
    global SANS, MONO, SIZE
    if root.tk.call("tk", "windowingsystem") == "aqua":
        SIZE = 13                           # macOS counts 72 points per inch: 11 would be tiny
    SANS = _pick(root, ("Ubuntu Sans", "Inter", "Noto Sans", "Cantarell", "DejaVu Sans", "Helvetica Neue")) or "TkDefaultFont"
    MONO = _pick(root, ("Ubuntu Sans Mono", "JetBrains Mono", "Ubuntu Mono", "DejaVu Sans Mono", "Menlo")) or "TkFixedFont"
    for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont", "TkHeadingFont", "TkCaptionFont",
                 "TkSmallCaptionFont", "TkIconFont", "TkTooltipFont"):
        try:
            tkfont.nametofont(name, root).configure(family=SANS, size=SIZE)
        except Exception:
            pass
    try:
        tkfont.nametofont("TkFixedFont", root).configure(family=MONO, size=SIZE)
    except Exception:
        pass

    root.configure(bg=BG)
    o = root.option_add
    for k, v in (("*Background", BG), ("*Foreground", FG), ("*activeBackground", BTN_ACTIVE),
                 ("*activeForeground", FG), ("*selectBackground", SEL), ("*selectForeground", FG),
                 ("*insertBackground", FG), ("*highlightBackground", BG), ("*highlightColor", SEL),
                 ("*disabledForeground", DISABLED), ("*troughColor", FIELD),
                 ("*Text.Background", FIELD), ("*Text.relief", "flat"), ("*Text.borderWidth", 0),
                 ("*Text.highlightThickness", 1), ("*Text.highlightBackground", BORDER),
                 ("*Entry.Background", FIELD), ("*Listbox.Background", FIELD),
                 ("*Button.Background", BTN), ("*Button.relief", "flat"), ("*Button.borderWidth", 0),
                 ("*Button.highlightThickness", 0), ("*Button.cursor", "hand2"),
                 ("*Label.Background", BG),
                 ("*Menu.Background", PANEL), ("*Menu.relief", "flat"), ("*Menu.selectColor", ACCENT),
                 ("*Menu.activeBorderWidth", 3), ("*Menu.activeBackground", SEL), ("*Canvas.Background", BG),
                 ("*TCombobox*Listbox.Background", FIELD), ("*TCombobox*Listbox.Foreground", FG),
                 ("*TCombobox*Listbox.selectBackground", SEL), ("*TCombobox*Listbox.selectForeground", FG),
                 ("*TCombobox*Listbox.font", (SANS, SIZE))):
        o(k, v)

    s = ttk.Style(root)
    if "clam" in s.theme_names():
        s.theme_use("clam")                 # the only built-in theme that takes all colours
    # Flat: light/dark bevel colours equal to the fill, thin quiet borders.
    s.configure(".", background=BG, foreground=FG, fieldbackground=FIELD, bordercolor=BORDER,
                darkcolor=BG, lightcolor=BG, troughcolor=FIELD, focuscolor=BG,
                selectbackground=SEL, selectforeground=FG, insertcolor=FG, arrowcolor=FG_DIM,
                font=(SANS, SIZE))
    s.map(".", foreground=[("disabled", DISABLED)], background=[("disabled", BG)])
    s.configure("TFrame", background=BG)
    s.configure("TLabel", background=BG, foreground=FG)
    s.configure("TLabelframe", background=BG, bordercolor=BORDER, lightcolor=BORDER, darkcolor=BORDER,
                relief="solid", borderwidth=1)
    s.configure("TLabelframe.Label", background=BG, foreground=ACCENT, font=(SANS, SIZE + 1, "bold"),
                padding=(4, 0))
    s.configure("TButton", background=BTN, foreground=FG, bordercolor=BG, lightcolor=BTN, darkcolor=BTN,
                padding=(12, 5), relief="flat", focusthickness=0, anchor="center")
    s.map("TButton", background=[("pressed", SEL), ("active", BTN_ACTIVE), ("disabled", PANEL)],
          bordercolor=[("focus", SEL)],
          lightcolor=[("pressed", SEL), ("active", BTN_ACTIVE)],
          darkcolor=[("pressed", SEL), ("active", BTN_ACTIVE)],
          foreground=[("disabled", DISABLED)])
    s.configure("Accent.TButton", background=SEL, bordercolor=SEL, lightcolor=SEL, darkcolor=SEL)
    s.map("Accent.TButton", background=[("active", "#38a869")])
    s.configure("Small.TButton", padding=(8, 5), width=-1)
    s.configure("Step.TButton", padding=(6, 5), width=-4)
    s.configure("RX.TEntry", foreground=ACCENT, padding=(8, 2))
    s.configure("TX.TEntry", foreground=WARN, padding=(8, 2))
    s.configure("Bar.TFrame", background=PANEL)
    s.configure("Bar.TLabel", background=PANEL, foreground=FG_DIM, font=(SANS, SIZE - 1))
    # choice as joined push buttons (no indicator)
    s.layout("Seg.TRadiobutton", [("Radiobutton.border", {"sticky": "nswe", "children": [
        ("Radiobutton.padding", {"sticky": "nswe", "children": [("Radiobutton.label", {"sticky": "nswe"})]})]})])
    s.configure("Seg.TRadiobutton", background=BTN, foreground=FG, padding=(10, 6), relief="flat",
                borderwidth=0, anchor="center")
    s.map("Seg.TRadiobutton", background=[("disabled", PANEL), ("selected", SEL), ("active", BTN_ACTIVE)],
          foreground=[("disabled", DISABLED), ("selected", "#ffffff")])
    for w in ("TCheckbutton", "TRadiobutton"):
        s.configure(w, background=BG, foreground=FG, indicatorbackground=FIELD, indicatorforeground=FG,
                    indicatormargin=(0, 0, 6, 0), padding=2, upperbordercolor=BORDER, lowerbordercolor=BORDER)
        s.map(w, background=[("active", BG)], foreground=[("disabled", DISABLED), ("active", ACCENT)],
              indicatorbackground=[("selected", SEL), ("pressed", BTN_ACTIVE)])
    _indicators(root, s)
    s.configure("TEntry", fieldbackground=FIELD, foreground=FG, insertcolor=FG, bordercolor=BORDER,
                lightcolor=FIELD, darkcolor=FIELD, padding=(6, 4))
    s.map("TEntry", fieldbackground=[("disabled", PANEL), ("readonly", PANEL)],
          bordercolor=[("focus", SEL)], lightcolor=[("focus", SEL)])
    s.configure("TSpinbox", fieldbackground=FIELD, foreground=FG, arrowcolor=FG_DIM, background=BTN,
                bordercolor=BORDER, lightcolor=FIELD, darkcolor=FIELD, padding=(6, 3), arrowsize=13)
    s.map("TSpinbox", bordercolor=[("focus", SEL)], background=[("active", BTN_ACTIVE)])
    s.configure("TCombobox", fieldbackground=FIELD, foreground=FG, background=BTN, arrowcolor=FG_DIM,
                bordercolor=BORDER, lightcolor=FIELD, darkcolor=FIELD, padding=(6, 4), arrowsize=14)
    s.map("TCombobox", fieldbackground=[("readonly", FIELD), ("disabled", PANEL)],
          foreground=[("readonly", FG), ("disabled", DISABLED)], background=[("active", BTN_ACTIVE)],
          bordercolor=[("focus", SEL)],
          selectbackground=[("readonly", FIELD)], selectforeground=[("readonly", FG)])

    # Notebook: tabs as a quiet strip, the selected one marked in green.
    s.configure("TNotebook", background=BG, bordercolor=BORDER, lightcolor=BG, darkcolor=BG,
                tabmargins=(0, 0, 0, 0), padding=(0, 4, 0, 0))
    s.configure("TNotebook.Tab", background=BG, foreground=FG_DIM, padding=(12, 7),
                bordercolor=BG, lightcolor=BG, darkcolor=BG, font=(SANS, SIZE))
    s.map("TNotebook.Tab", background=[("selected", PANEL), ("active", PANEL)],
          foreground=[("selected", ACCENT), ("active", FG)],
          lightcolor=[("selected", ACCENT)], bordercolor=[("selected", BORDER)],
          expand=[("selected", (0, 0, 0, 0))])

    # Sliders: thin rounded track with a round knob (images, the clam slider is a block).
    track_h = _track(root, 40, 4, TRACK, BG, True)
    track_v = _track(root, 40, 4, TRACK, BG, False)
    knob = _disc(root, 18, SLIDER, "#1d6b3d", BG)
    knob_act = _disc(root, 18, "#86efac", "#1d6b3d", BG)
    knob_dis = _disc(root, 18, DISABLED, BORDER, BG)
    try:
        s.element_create("Flat.Horizontal.Scale.trough", "image", track_h, border=(10, 0), sticky="ew")
        s.element_create("Flat.Vertical.Scale.trough", "image", track_v, border=(0, 10), sticky="ns")
        s.element_create("Flat.Scale.slider", "image", knob,
                         ("disabled", knob_dis), ("active", knob_act), ("pressed", knob_act))
    except Exception:
        pass                                 # already created (second root in tests)
    s.layout("Horizontal.TScale", [("Flat.Horizontal.Scale.trough", {"sticky": "ew", "children": [
        ("Flat.Scale.slider", {"side": "left", "sticky": ""})]})])
    s.layout("Vertical.TScale", [("Flat.Vertical.Scale.trough", {"sticky": "ns", "children": [
        ("Flat.Scale.slider", {"side": "top", "sticky": ""})]})])
    s.configure("Horizontal.TScale", background=BG)
    s.configure("Vertical.TScale", background=BG)

    for w in ("Horizontal.TScrollbar", "Vertical.TScrollbar"):
        s.configure(w, background=BTN, troughcolor=BG, bordercolor=BG, lightcolor=BTN, darkcolor=BTN,
                    arrowcolor=FG_DIM, gripcount=0, arrowsize=12)
        s.map(w, background=[("active", BTN_ACTIVE)], lightcolor=[("active", BTN_ACTIVE)],
              darkcolor=[("active", BTN_ACTIVE)])
    for w in ("Horizontal.TProgressbar", "Vertical.TProgressbar"):
        s.configure(w, background=ACCENT, troughcolor=FIELD, bordercolor=FIELD, lightcolor=ACCENT,
                    darkcolor=ACCENT, thickness=10)
    s.configure("Treeview", background=FIELD, fieldbackground=FIELD, foreground=FG, rowheight=24,
                bordercolor=BORDER)
    s.map("Treeview", background=[("selected", SEL)])
    s.configure("Treeview.Heading", background=PANEL, foreground=FG_DIM, bordercolor=BORDER,
                lightcolor=PANEL, darkcolor=PANEL, font=(SANS, SIZE, "bold"))
    s.configure("TSeparator", background=BORDER)
    s.configure("TPanedwindow", background=BG)
    s.configure("Sash", sashthickness=6, gripcount=0, background=BORDER)
    return s
