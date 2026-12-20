from pathlib import Path
import sys

import pytest

pytest.importorskip("esphome")
sys.path.insert(0, str(Path(__file__).parents[2] / "components"))
from hoymiles_dtu_base import CMT, MODELS, NRF24, model_name  # noqa: E402

# (radio, layout, serial prefixes) -> models, per OpenDTU (the HM_*, HMS_* and HERF_* classes) and Ahoy.
EXPECTED = {
    (NRF24, "HM_1CH_LAYOUT", "1022 1121 1122"): "HM-300, HM-350, HM-400",
    (NRF24, "HM_2CH_LAYOUT", "1042 1141 1142"): "HM-600, HM-700, HM-800",
    (NRF24, "HM_4CH_LAYOUT", "1062 1161 1162"): "HM-1000, HM-1200, HM-1500",
    (NRF24, "HM_4CH_LAYOUT", "2801"): "HERF-1600, HERF-1800",
    (NRF24, "HERF_1CH_LAYOUT", "2841"): "HERF-300",
    (NRF24, "HMS_2CH_LAYOUT", "2821"): "HERF-600, HERF-800",
    (CMT, "HM_1CH_LAYOUT", "1124"): "HMS-300, HMS-350, HMS-400, HMS-450, HMS-500",
    (CMT, "HMS_1CH_V2_LAYOUT", "1125 1400"): "HMS-450 v2, HMS-500 v2",
    (
        CMT,
        "HMS_2CH_LAYOUT",
        "1143 1144 1146 114A 1410",
    ): "HMS-600, HMS-700, HMS-800, HMS-900, HMS-1000",
    (CMT, "HMS_4CH_LAYOUT", "1164 1166 1420 1421"): "HMS-1600, HMS-1800, HMS-2000",
}


def test_every_model_has_its_family():
    """A wrong layout decodes to plausible nonsense, so nothing else would notice."""
    models = {}
    for model, family in MODELS.items():
        layout = str(family.layout).rpartition("::")[2]
        key = (family.radio, layout, " ".join(family.prefixes))
        models.setdefault(key, []).append(model_name(model))
    assert {key: ", ".join(names) for key, names in models.items()} == EXPECTED
