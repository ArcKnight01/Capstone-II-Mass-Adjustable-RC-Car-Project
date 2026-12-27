"""Hardware-free algebra and sensor boundary regressions."""
from datetime import datetime, timedelta, timezone
from unittest.mock import Mock, PropertyMock, patch

import numpy as np
import pytest

import ExtendedKalmanFilter as model
from ConfigLoader import load_config_bundle
from Controller import Controller
from GPS_System import GPS_System
from IMU import IMU, OrientationSource
from NavigationMode import NavigationMode
from Odometry import Odometry


def test_scalar_lecture_update():
    ekf = model.ExtendedKalmanFilter.from_default_config()
    ekf.initialize(covariance=4 * np.eye(11))
    observation = np.eye(11)[:1]
    ekf.update(np.array([5.]), lambda x: x[:1], observation, np.eye(1))
    assert ekf.state[0] / 5 == pytest.approx(.8)
    assert ekf.state[0] == pytest.approx(4)
    assert ekf.covariance[0, 0] == pytest.approx(.8)


@pytest.mark.parametrize("yaw", [-np.pi, .37, np.pi])
def test_jacobians_and_covariance(yaw):
    ekf = model.ExtendedKalmanFilter.from_default_config()
    ekf.initialize(yaw_rad=yaw, velocity_x_body_mps=2, velocity_y_body_mps=-1)
    np.testing.assert_allclose(model.h_gps_velocity_jacobian_2d(ekf.state),
                               model.numerical_jacobian(model.h_gps_velocity_2d, ekf.state), atol=1e-8)
    transition = model.numerical_jacobian(
        lambda x: ekf.propagate_process_model(x, 1, 0, .1), ekf.state, angle_index=2)
    np.testing.assert_allclose(transition[2], np.eye(11)[2] + .1 * np.eye(11)[7], atol=1e-8)
    ekf.predict(1, .1)
    assert ekf.covariance[2, 2] < 1
    ekf.update_yaw(yaw + 2 * np.pi)
    assert abs(model.wrap_angle_rad(ekf.state[2] - yaw)) < 1e-7
    np.testing.assert_allclose(ekf.covariance, ekf.covariance.T, atol=1e-12)
    assert np.linalg.eigvalsh(ekf.covariance).min() >= -1e-12


def test_bundle_overrides():
    bundle = load_config_bundle()
    assert tuple(bundle["ekf"]["state_definition"]["current_runtime_state"]) == model.STATE_VECTOR_2D
    bundle["ekf"]["initial_covariance"]["position_sigma_m"] = 7
    bundle["ekf"]["process_noise"]["model_yaw_accel_sigma_radps2"] = 3
    bundle["ekf"]["measurement_noise"]["imu_yaw_sigma_rad"] = .4
    ekf = model.ExtendedKalmanFilter.from_config_bundle(bundle)
    ekf.initialize()
    assert ekf.covariance[0, 0] == 49
    assert model.default_measurement_noise(ekf.noise)["imu_yaw"][0, 0] == pytest.approx(.16)
    for dt in (.01, .1, .25):
        covariance = model.default_process_noise(ekf.noise, dt)
        influence = [.5 * dt**2, dt]
        np.testing.assert_allclose(covariance[np.ix_([2, 7], [2, 7])], 9 * np.outer(influence, influence))
        assert np.linalg.eigvalsh(covariance).min() >= -1e-12


def test_gps_snapshots_and_gates():
    reader = GPS_System(enabled=False)
    now = datetime.now(timezone.utc)
    report = dict(mode=3, lat=42., lon=-71., speed=.2, track=90., time=now.isoformat(), epx=3)
    reader._GPS_System__update_from_tpv(report)
    fix = reader.get_data()
    reader._GPS_System__update_from_tpv(dict(mode=2, lat=42., time=report["time"]))
    partial = reader.get_data()
    assert all(partial[key] is None for key in ("longitude", "speed_m_s", "track_deg", "epx_m"))
    ekf = model.ExtendedKalmanFilter.from_default_config()
    ekf.initialize()
    for invalid in (partial, dict(fix, has_2d_fix=False), dict(fix, longitude=None),
                    dict(fix, latitude=np.nan), dict(fix, mode=1),
                    dict(fix, timestamp_datetime=now - timedelta(seconds=3)),
                    dict(fix, timestamp_datetime=now + timedelta(seconds=30)),
                    dict(fix, timestamp_datetime=None, timestamp=None)):
        assert ekf.update_from_gps_data(invalid) == []
    for index, changes in enumerate((dict(speed_m_s=.19), dict(track_deg=np.inf), dict(speed_m_s=None))):
        position = dict(fix, timestamp_datetime=now - timedelta(milliseconds=500 - index), **changes)
        assert len(ekf.update_from_gps_data(position)) == 1
    assert len(ekf.update_from_gps_data(fix)) == 2
    assert ekf.update_from_gps_data(fix) == ekf.update_from_gps_data(position) == []
    noise = model.gps_measurement_noise_from_data(dict(epx_m=-1, epy_m=np.nan, eps_m_s=0), ekf.noise)
    np.testing.assert_allclose(noise["gps_position"], np.eye(2) * 2.5**2)
    np.testing.assert_allclose(noise["gps_velocity"], np.eye(2) * .05**2)


def test_injection_and_initialization_without_controller_runtime():
    controller = Controller.__new__(Controller)
    controller._navigation_mode = NavigationMode.EKF_GPS_IMU
    controller._ekf = model.ExtendedKalmanFilter.from_default_config()
    controller._ekf_initialized = False
    fix = dict(timestamp=datetime.now(timezone.utc).isoformat(), has_2d_fix=True,
               latitude=42., longitude=-71., speed_m_s=2, track_deg=90)
    controller.inject_gps_data(fix)
    controller.inject_gps_data(dict(latitude=42.))
    controller._try_init_ekf(0, 0, 0)
    assert not controller._ekf_initialized
    controller.inject_gps_data(fix)
    controller._try_init_ekf(0, 0, 0)
    assert controller._ekf_initialized
    assert controller._ekf.update_from_gps_data(fix) == []
    controller._ekf = Mock()
    controller._run_ekf_step({"imu_is_fresh": False}, 0, .1)
    assert not controller._ekf.mock_calls


def test_corrected_cache_and_invalid_channels():
    imu = IMU.__new__(IMU)
    imu._IMU__sensor = Mock(linear_acceleration=(3, 4, 5), acceleration=(3, 4, 5), gravity=(3, 4, 5),
                            gyro=(1, 2, 3), euler=(1, 2, 3))
    imu._IMU__linear_acceleration_offset = np.ones(3)
    imu._IMU__raw_acceleration_offset = np.ones(3)
    imu._IMU__gravity_offset = np.ones(3)
    imu._IMU__orientation_source = OrientationSource.BNO055
    reads = [imu.get_linear_acceleration, imu.get_raw_acceleration, imu.get_gravity_vector]
    assert [read() for read in reads] == [(2, 3, 4)] * 3
    imu.get_raw_gyro()
    imu.get_euler_angles()
    imu._IMU__sensor = Mock(gyro=(1, None, 2), euler=(np.nan, 1, 2))
    assert imu.get_raw_gyro() == (1, 2, 3)
    assert imu.get_euler_angles() == (2, 3, 1)
    assert not imu.gyro_is_fresh and not imu.orientation_is_fresh
    with patch.object(type(imu._IMU__sensor), "linear_acceleration", create=True,
                      new_callable=PropertyMock, side_effect=OSError):
        assert imu.get_linear_acceleration() == (2, 3, 4)
        assert not imu.acceleration_is_fresh
    imu._IMU__sensor = None
    for _ in range(3):
        assert [read() for read in reads] == [(2, 3, 4)] * 3
        assert not imu.acceleration_is_fresh


def test_mahony_radians():
    imu = IMU.__new__(IMU)
    imu._IMU__enable_external_fusion = True
    imu._IMU__mahony_use_magnetometer = False
    imu._IMU__mahony_kp = imu._IMU__mahony_ki = 0
    imu._IMU__mahony_quaternion = np.array([1., 0, 0, 0])
    q = imu.update_external_fusion(.1, acceleration=(0, 0, 1), gyro=(0, 0, 1), magnetic=(1, 0, 0))
    assert q[3] / q[0] == pytest.approx(.05)


def test_odometry_one_orientation_and_trapezoids():
    imu = Mock(gyro_is_fresh=True, acceleration_is_fresh=True, orientation_is_fresh=True)
    imu.get_zeroed_orientation.return_value = imu.get_raw_gyro.return_value = (0, 0, 0)
    imu.update_external_fusion.return_value = (1., 0, 0, 0)
    imu.get_linear_acceleration.return_value = (2., 0, 0)
    with patch("Odometry.time.sleep"):
        odometry = Odometry(imu=imu, enabled=False, calibrate_imu=False,
                            orientation_source=OrientationSource.MAHONY,
                            filter_linear_acceleration=False, low_pass_linear_acceleration=False)
    odometry.update(.1)
    imu.update_external_fusion.assert_called_once_with(dt=.1, reuse_sample=True)
    imu.get_quaternion.assert_not_called()
    imu.get_euler_angles.assert_not_called()
    data = odometry.get_data()
    assert data["imu_is_fresh"]
    assert data["velocity"][0] == pytest.approx(.1)
    assert data["position"][0] == pytest.approx(.005)

    imu.gyro_is_fresh = False
    odometry.update(.1)
    assert not odometry.get_data()["imu_is_fresh"]


def test_mahony_cached_vectors_and_bias():
    imu = IMU.__new__(IMU)
    imu._IMU__enable_external_fusion = True
    imu._IMU__mahony_use_magnetometer = False
    imu._IMU__mahony_kp = imu._IMU__mahony_ki = 0
    imu._IMU__mahony_quaternion = np.array([1., 0, 0, 0])
    imu._IMU__last_raw_gyro = (0, 0, 1.5)
    imu._IMU__raw_gyro_bias = np.array([0., 0., .5])
    imu._IMU__last_raw_acceleration = (0, 0, 1)
    imu._IMU__last_raw_magnetometer = (1, 0, 0)
    imu._IMU__raw_acceleration_bias = imu._IMU__raw_magnetometer_bias = np.zeros(3)
    imu._IMU__raw_acceleration_correction_matrix = np.eye(3)
    imu._IMU__raw_magnetometer_correction_matrix = np.eye(3)
    imu.raw_acceleration_is_fresh = imu.gyro_is_fresh = True
    q = imu.update_external_fusion(.1, reuse_sample=True)
    assert q[3] / q[0] == pytest.approx(.05)
    imu.gyro_is_fresh = False
    assert imu.update_external_fusion(.1, reuse_sample=True) == q
    assert not imu.orientation_is_fresh
