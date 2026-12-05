def test_camera_module_can_be_imported_without_hardware():
    from src.hardware.camera import Camera

    assert Camera is not None
