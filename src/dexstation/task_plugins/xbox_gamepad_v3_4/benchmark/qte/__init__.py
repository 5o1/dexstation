"""Quick-time event benchmark using the asset's 1 kHz device signal."""


QTE_SPEC_VERSION = "qte-spec-1.2"


def known_revision(value):
    return isinstance(value, str) and value.strip().lower() not in {
        "", "unknown", "unavailable", "exploratory",
    }


def identity_label(provenance):
    if all(known_revision(provenance.get(key)) for key in ("revision", "controller_revision")):
        return "known"
    return "exploratory"


def require_known_identity(provenance):
    if identity_label(provenance or {}) != "known":
        raise ValueError("official and held-out comparisons require known build and controller revisions")
