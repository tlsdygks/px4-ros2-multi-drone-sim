from pyulog import ULog
import numpy as np

for fpath in [
    "/home/yohan/PX4-Autopilot/log/2026-03-28/10_00_47.ulg",
    "/home/yohan/PX4-Autopilot/log/2026-03-28/10_00_48.ulg",
]:
    print(f"\n{'='*60}")
    print(f"FILE: {fpath.split('/')[-1]}")
    print(f"{'='*60}")

    ulog = ULog(fpath)
    t0 = ulog.start_timestamp / 1e6
    duration = (ulog.last_timestamp - ulog.start_timestamp) / 1e6

    print(f"비행 시간: {duration:.1f}초 ({duration/60:.1f}분)")
    print(f"Boot UTC: {ulog.start_timestamp}")

    # 사용 가능한 토픽 목록
    topic_names = [d.name for d in ulog.data_list]
    print(f"토픽 수: {len(topic_names)}")

    # vehicle_status
    vs_name = 'vehicle_status_v2' if 'vehicle_status_v2' in topic_names else 'vehicle_status'
    if vs_name in topic_names:
        vs = ulog.get_dataset(vs_name).data
        ts = vs['timestamp'] / 1e6 - t0
        nav = vs['nav_state']
        arm = vs['arming_state']

        # nav_state 레이블
        nav_labels = {0:'Manual',2:'POSCTL',3:'AUTO_MISSION',4:'AUTO_LOITER',
                      6:'RTL',14:'OFFBOARD',15:'ORBIT',17:'TAKEOFF',18:'LAND',19:'FOLLOW'}

        print("\n[NAV_STATE 타임라인]")
        prev = None
        state_start = 0
        for i, (t, n) in enumerate(zip(ts, nav)):
            if n != prev:
                if prev is not None:
                    lbl = nav_labels.get(int(prev), f'UNKNOWN({int(prev)})')
                    print(f"  {state_start:6.1f}s ~ {t:6.1f}s  ({t-state_start:.1f}s)  {lbl}")
                prev = n
                state_start = t
        lbl = nav_labels.get(int(prev), f'UNKNOWN({int(prev)})')
        print(f"  {state_start:6.1f}s ~ {ts[-1]:6.1f}s  ({ts[-1]-state_start:.1f}s)  {lbl}  [최종]")

        print("\n[ARM 상태 전환]")
        prev_arm = None
        arm_labels = {1:'INIT',2:'STANDBY',3:'ARMED',4:'STANDBY_ERROR',6:'SHUTDOWN'}
        for t, a in zip(ts, arm):
            if a != prev_arm:
                print(f"  {t:6.1f}s  arming_state={arm_labels.get(int(a), int(a))}")
                prev_arm = a

        # Offboard 진입 시각
        ob_mask = nav == 14
        if ob_mask.any():
            first_ob = ts[ob_mask][0]
            print(f"\n[OFFBOARD 첫 진입] {first_ob:.1f}s")
        else:
            print("\n[OFFBOARD] 진입 없음")

        # LAND 상태
        land_mask = nav == 18
        if land_mask.any():
            first_land = ts[land_mask][0]
            print(f"[LAND 상태 시작] {first_land:.1f}s")

    # vehicle_local_position
    lp_name = 'vehicle_local_position_v1' if 'vehicle_local_position_v1' in topic_names else 'vehicle_local_position'
    if lp_name in topic_names:
        lp = ulog.get_dataset(lp_name).data
        ts_lp = lp['timestamp'] / 1e6 - t0
        z = lp['z']  # NED (음수=위)
        alt = -z
        vx = lp['vx']
        vy = lp['vy']
        vz = lp['vz']
        speed_3d = np.sqrt(vx**2 + vy**2 + vz**2)
        speed_xy = np.sqrt(vx**2 + vy**2)

        print(f"\n[고도/속도]")
        print(f"  최대 고도: {alt.max():.2f}m @ {ts_lp[alt.argmax()]:.1f}s")
        print(f"  최종 고도: {alt[-1]:.2f}m")
        print(f"  최대 3D속도: {speed_3d.max():.2f} m/s @ {ts_lp[speed_3d.argmax()]:.1f}s")
        print(f"  최대 XY속도: {speed_xy.max():.2f} m/s")

        # 이륙 판정 (1m 이상)
        took_off = alt > 1.0
        if took_off.any():
            first_takeoff = ts_lp[took_off][0]
            print(f"  이륙 감지 (1m 돌파): {first_takeoff:.1f}s")
        else:
            print(f"  이륙 감지: NO (최대 {alt.max():.2f}m)")

        # 착륙 판정 (마지막 10초 평균 고도)
        last_mask = ts_lp > ts_lp[-1] - 10
        avg_final_alt = alt[last_mask].mean()
        print(f"  최종 10초 평균 고도: {avg_final_alt:.2f}m {'(착륙 완료)' if avg_final_alt < 0.5 else '(착륙 불완전)'}")

    # 배터리
    if 'battery_status_v1' in topic_names:
        bat = ulog.get_dataset('battery_status_v1').data
        remaining = bat['remaining']
        print(f"\n[배터리]")
        print(f"  시작: {remaining[0]*100:.1f}%  종료: {remaining[-1]*100:.1f}%  최저: {remaining.min()*100:.1f}%")

    # failure_detector
    if vs_name in topic_names:
        vs = ulog.get_dataset(vs_name).data
        if 'failure_detector_status' in vs:
            fd = vs['failure_detector_status']
            failures = fd[fd > 0]
            if len(failures):
                print(f"\n[경고] failure_detector 발생 {len(failures)}회, 값: {np.unique(failures)}")
            else:
                print(f"\n[Failure Detector] 이상 없음")
