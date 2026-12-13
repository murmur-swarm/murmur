"""Backward compatibility after the Bravo -> Murmur rename (Oct 2026)."""

from simulator.config.config_models import RangeBiasProfile


def test_legacy_bias_profile_name_maps_to_bp400_profile() -> None:
    # Stored campaign results still use the pre-rename value.
    assert RangeBiasProfile("bravo_empirical") is RangeBiasProfile.BP400_EMPIRICAL
    assert RangeBiasProfile("bp400_empirical") is RangeBiasProfile.BP400_EMPIRICAL
