"""Every text of the GUI has a German translation, and no German text is left in the program."""
import os
os.environ.setdefault("QO100_LANG", "de")             # one language for the whole test run
import ast
import re
import string
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from i18n_de import DE  # noqa: E402

FILES = ["gui.py", "gui_widgets.py", "theme.py", "osdep.py", *sorted(p.name for p in ROOT.glob("p4_*.py"))]
SAME = {"Name", "Name:", "PTT", "TUNE"}                    # the same word in both languages


def fields(t):
    return sorted((n or "", s, c) for _t, n, s, c in string.Formatter().parse(t) if n is not None)


class TranslationTest(unittest.TestCase):
    def test_texts(self):
        used, missing, german = set(), [], []
        for name in FILES:
            tree = ast.parse((ROOT / name).read_text())
            doc = {id(n.value) for n in ast.walk(tree) if isinstance(n, ast.Expr)}
            inside = set()
            for n in ast.walk(tree):
                if isinstance(n, ast.Call) and getattr(n.func, "id", "") == "tr":
                    a = n.args[0]
                    self.assertTrue(isinstance(a, ast.Constant), f"{name}:{n.lineno}: tr() needs a plain text")
                    inside.add(id(a))
                    used.add(a.value)
                    if a.value not in DE and a.value not in SAME:
                        missing.append(f"{name}:{n.lineno}: {a.value!r}")
            for n in ast.walk(tree):
                if isinstance(n, ast.Constant) and isinstance(n.value, str) and id(n) not in doc | inside \
                        and re.search(r"[äöüßÄÖÜ]", n.value) and len(n.value) > 2:
                    german.append(f"{name}:{n.lineno}: {n.value!r}")
        self.assertEqual(missing, [])
        self.assertEqual([g for g in german if "Language / Sprache" not in g and "Programm jetzt" not in g and "Gilt ab" not in g], [])
        self.assertEqual(sorted(set(DE) - used), [])

    def test_place_holders(self):
        for en, de in DE.items():
            if re.search(r"\{\d", en):
                self.assertEqual(fields(en), fields(de), en)


if __name__ == "__main__":
    unittest.main()
