from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def test_documentation_contains_required_model_and_reproduction_sections():
    model = (ROOT / "MODEL.md").read_text(encoding="utf-8")
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    for term in ("R(theta) J v_body", "x[k+8]", "27", "Gauss", "OSQP", "stability"):
        assert term in model
    for term in ("pytest", "--suite main", "results/<timestamp>", "config_used.yaml"):
        assert term in readme
