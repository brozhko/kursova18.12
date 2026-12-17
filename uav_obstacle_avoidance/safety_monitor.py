from typing import Optional, Tuple


class SafetyMonitor:
    def __init__(
        self,
        sensor_timeout_s: float = 5.0,
        no_path_timeout_s: float = 5.0,
        mission_timeout_s: float = 240.0,
        critical_distance_m: float = 0.30,
        takeoff_timeout_s: float = 30.0,
        segment_timeout_s: float = 60.0,
        max_service_failures: int = 5,
    ):
        self.sensor_timeout = float(sensor_timeout_s)
        self.no_path_timeout = float(no_path_timeout_s)
        self.mission_timeout = float(mission_timeout_s)
        self.critical_dist = float(critical_distance_m)
        self.takeoff_timeout = float(takeoff_timeout_s)
        self.segment_timeout = float(segment_timeout_s)
        self.max_service_failures = int(max_service_failures)
        self.no_path_since: Optional[float] = None

    def check(
        self,
        now: float,
        last_pose_t: float,
        last_scan_t: float,
        mission_start_t: Optional[float],
        min_lidar_r: float,
        path_found: bool,
        armed: bool,
        active_flight: bool,
        in_takeoff: bool = False,
        takeoff_start_t: Optional[float] = None,
        segment_start_t: Optional[float] = None,
        service_failures: int = 0,
        tf_ready: bool = True,
    ) -> Tuple[bool, str]:
        if last_pose_t > 0.0 and (now - last_pose_t) > self.sensor_timeout:
            return False, 'Втрата даних одометрії (тайм-аут)'
        if last_scan_t > 0.0 and (now - last_scan_t) > self.sensor_timeout:
            return False, 'Втрата даних LiDAR (тайм-аут)'
        if active_flight and not tf_ready:
            return False, 'Відсутня потрібна TF-трансформація'
        if service_failures >= self.max_service_failures:
            return False, f'Відмова сервісу керування ArduPilot ({service_failures} спроб поспіль)'
        if active_flight and not armed:
            return False, 'Неочікуване роззброєння двигунів у польоті'
        if active_flight and min_lidar_r < self.critical_dist:
            msg = (
                f'Критичне зближення з перешкодою '
                f'({min_lidar_r:.2f} м < {self.critical_dist:.2f} м)'
            )
            return False, msg
        if (in_takeoff and takeoff_start_t is not None
                and (now - takeoff_start_t) > self.takeoff_timeout):
            return False, 'Перевищено допустимий час зльоту'
        if (active_flight and segment_start_t is not None
                and (now - segment_start_t) > self.segment_timeout):
            return False, 'Перевищено допустимий час проходження ділянки маршруту'
        if mission_start_t is not None and (now - mission_start_t) > self.mission_timeout:
            return False, 'Перевищено граничний час виконання місії'
        if not path_found:
            if self.no_path_since is None:
                self.no_path_since = now
            elif (now - self.no_path_since) > self.no_path_timeout:
                return False, 'Маршрут не знайдено або не оновлено протягом допустимого часу'
        else:
            self.no_path_since = None
        return True, 'OK'
