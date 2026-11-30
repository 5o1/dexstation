"""Canonical G20 joint order, preserved from the station-derived model definition."""
LEGACY_G20_HAND_MODEL = "g20-pbr-v0.1.1"
L25_G20_HAND_MODEL = "g20-l25-joints@d0224b8da58802fe7cb2e35dcc9771693c4543b6+pbr-v0.1.1"
SAPIEN_HAND_MIMIC = "native"
LEGACY_SAPIEN_HAND_MIMIC = "fixed_tendon"

G20_JOINT_NAMES = (
    "thumb_cmc_roll", "thumb_cmc_yaw", "thumb_cmc_pitch", "thumb_mcp", "thumb_ip",
    "index_mcp_roll", "index_mcp_pitch", "index_pip", "index_dip",
    "middle_mcp_roll", "middle_mcp_pitch", "middle_pip", "middle_dip",
    "ring_mcp_roll", "ring_mcp_pitch", "ring_pip", "ring_dip",
    "pinky_mcp_roll", "pinky_mcp_pitch", "pinky_pip", "pinky_dip",
)
G20_MIMIC_JOINT_NAMES = ("thumb_ip", "index_dip", "middle_dip", "ring_dip", "pinky_dip")
