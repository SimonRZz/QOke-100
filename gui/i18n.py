"""Language of the GUI. The texts in the program are English; tr() returns the German one from i18n_de.py when
German is chosen (Settings, Station; stored as "lang" in ~/.qo100_rx.json). Read once at the start of the program:
a change takes effect after a restart. QO100_LANG=en|de overrides the setting."""
import json
import os

LANGS = (("English", "en"), ("Deutsch", "de"))


def stored():
    env = os.environ.get("QO100_LANG")
    if env in ("en", "de"):
        return env
    try:
        with open(os.path.expanduser("~/.qo100_rx.json")) as f:
            v = json.load(f).get("lang")
        return v if v in ("en", "de") else "en"
    except (OSError, ValueError, AttributeError):
        return "en"


LANG = stored()
if LANG == "de":
    from i18n_de import DE as _TEXTS
else:
    _TEXTS = {}


def tr(text):
    return _TEXTS.get(text, text)
