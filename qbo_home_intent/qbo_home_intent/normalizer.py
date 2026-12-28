"""Conservative French normalization; retain numeric syntax and scope boundaries."""
import re
import unicodedata


def normalize(text: str) -> str:
    text = unicodedata.normalize("NFKC", text).lower().replace("’", "'").replace("−", "-")
    text = "".join(c for c in unicodedata.normalize("NFKD", text)
                   if not unicodedata.combining(c))
    # Preserve decimal comma, sign, percent, units and direct entity IDs.
    text = re.sub(r"(?<=\d),(?=\d)", ".", text)
    text = re.sub(r"\b([ldjnmqs])'", lambda m: {
        "l": "le ", "d": "de ", "j": "je ", "n": "ne ", "m": "me ",
        "q": "q ", "s": "se "}[m[1]], text)
    text = text.replace("qu'", "que ").replace("c'", "ce ")
    # Historical YAML sometimes stores elisions as "l etat" / "d energie".
    # Match the spoken/typed apostrophe form without changing entity IDs.
    text = re.sub(r"(?<![\w.])([ld])\s+(?=[aeiouyh])",
                  lambda m: {"l": "le ", "d": "de "}[m[1]], text)
    # A hyphen inside an ordinary French word is a token boundary.
    text = re.sub(r"(?<=\w)-(?=[a-z])", " ", text)
    text = re.sub(r"[^\w\s.%°+\-]", " ", text)
    # End-of-sentence dots are not part of numeric or entity tokens.
    text = re.sub(r"\.(?![\w])", " ", text)
    return " ".join(text.split())
