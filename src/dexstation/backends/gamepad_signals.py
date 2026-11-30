"""Signal declarations from a loaded gamepad asset."""


def asset_declarations(gamepad):
    state = gamepad.gamepad_state()
    # v0.5.0 exposes the controller's declarations on the loaded handle.
    controller = gamepad._signal_controller
    names = [channel.name for channel in state.layout]
    available = [name for name, enabled in zip(names, state.available_mask, strict=True) if enabled]
    if set(available) != set(controller.available_channels):
        raise ValueError("asset channel declaration disagrees with the loaded state mask")
    return dict(layout_id=state.layout_id, device_id=state.device_id, channels=names,
                available_channels=available, contact_thresholds=dict(controller.contact_thresholds),
                stick_neutral={group.channels[0]: group.neutral_epsilon for group in controller.radial_groups})
