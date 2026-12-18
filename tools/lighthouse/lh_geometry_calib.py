#!/usr/bin/env python3
#
# Lighthouse base station geometry calibration (CLI version of the cfclient
# "Base station geometry wizard").
#
# Uses exactly the same estimation pipeline as cfclient (cflib.localization):
#   1. origin sample            (CF placed at the desired origin)
#   2. x-axis sample            (CF placed on +X, exactly --ref-dist m from origin)
#   3. xy-plane samples         (CF placed on the floor, not on the X axis, 1..n)
#   4. space samples            (move the CF around the flight space for N seconds)
#   5. solve -> align -> scale  -> save yaml -> (optional) upload & persist to CF
#
# Usage examples:
#   python3 tools/lighthouse/lh_geometry_calib.py --uri radio://0/80/2M/E7E7E7E7E7
#   python3 tools/lighthouse/lh_geometry_calib.py --status-only
#   python3 tools/lighthouse/lh_geometry_calib.py --from-raw lh_raw.pkl --no-upload
#   python3 tools/lighthouse/upload_config.py --uri ... lighthouse_config.yaml

import argparse
import logging
import pickle
import sys
import time
from threading import Event

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.mem import LighthouseMemHelper
from cflib.crazyflie.mem.lighthouse_memory import LighthouseBsGeometry
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.localization.lighthouse_config_manager import LighthouseConfigFileManager
from cflib.localization.lighthouse_config_manager import LighthouseConfigWriter
from cflib.localization.lighthouse_geometry_solver import LighthouseGeometrySolver
from cflib.localization.lighthouse_initial_estimator import LighthouseInitialEstimator
from cflib.localization.lighthouse_sample_matcher import LighthouseSampleMatcher
from cflib.localization.lighthouse_sweep_angle_reader import LighthouseSweepAngleAverageReader
from cflib.localization.lighthouse_sweep_angle_reader import LighthouseSweepAngleReader
from cflib.localization.lighthouse_system_aligner import LighthouseSystemAligner
from cflib.localization.lighthouse_system_scaler import LighthouseSystemScaler
from cflib.localization.lighthouse_types import LhCfPoseSample
from cflib.localization.lighthouse_types import LhDeck4SensorPositions
from cflib.localization.lighthouse_types import LhMeasurement

AVERAGE_TIMEOUT_S = 5.0


def bs_list(mask):
    """Bit mask -> human readable channel list (channel = id + 1)."""
    return [i + 1 for i in range(16) if mask & (1 << i)] if mask is not None else []


# ----------------------------------------------------------------------------
# Status
# ----------------------------------------------------------------------------
def show_status(cf, duration=3.0):
    toc = cf.log.toc.toc
    names = ['lighthouse.status', 'lighthouse.bsReceive', 'lighthouse.bsActive',
             'lighthouse.bsCalVal', 'lighthouse.bsGeoVal']
    names = [n for n in names if n.split('.')[1] in toc.get('lighthouse', {})]
    if not names:
        print('!! lighthouse log group not found: Lighthouse deck support is not in this firmware '
              '(CONFIG_DECK_LIGHTHOUSE).')
        return False

    latest = {}
    conf = LogConfig(name='lhstatus', period_in_ms=100)
    for n in names:
        conf.add_variable(n)
    conf.data_received_cb.add_callback(lambda ts, data, lc: latest.update(data))
    cf.log.add_config(conf)
    conf.start()
    time.sleep(duration)
    conf.stop()

    status_txt = {0: 'NOT RECEIVING', 1: 'MISSING DATA (geo/calib)', 2: 'TO ESTIMATOR (OK)'}
    st = latest.get('lighthouse.status')
    print(f"  status           : {st} {status_txt.get(st, '')}")
    print(f"  receiving (ch)   : {bs_list(latest.get('lighthouse.bsReceive'))}")
    print(f"  active (ch)      : {bs_list(latest.get('lighthouse.bsActive'))}")
    print(f"  calib valid (ch) : {bs_list(latest.get('lighthouse.bsCalVal'))}")
    print(f"  geo valid (ch)   : {bs_list(latest.get('lighthouse.bsGeoVal'))}")
    return True


def check_deck_and_system(cf):
    def get(name):
        try:
            return cf.param.get_value(name)
        except Exception:
            return None

    deck = get('deck.bcLighthouse4')
    print(f'  deck.bcLighthouse4 = {deck}')
    if deck is None:
        print('!! Firmware has no Lighthouse deck driver. Enable CONFIG_DECK_LIGHTHOUSE and reflash.')
        return False
    if str(deck) != '1':
        print('!! Lighthouse deck not detected. Check that the deck is mounted correctly.')
        return False

    sys_type = get('lighthouse.systemType')
    print(f'  lighthouse.systemType = {sys_type} (1 = V1 / HTC Vive 1.0, 2 = V2 / SteamVR 2.0)')
    if str(sys_type) == '1':
        print('!! System type is V1. V1 supports only 2 base stations. For 4 base stations use V2 '
              '(--system-type 2).')
    return True


# ----------------------------------------------------------------------------
# Sampling
# ----------------------------------------------------------------------------
def record_average_sample(cf):
    """Record one averaged (static) sample. Returns LhCfPoseSample or None."""
    done = Event()
    result = {}

    def ready_cb(averages):
        result.update(averages)
        done.set()

    reader = LighthouseSweepAngleAverageReader(cf, ready_cb)
    reader.start_angle_collection()
    if not done.wait(AVERAGE_TIMEOUT_S):
        reader.stop_angle_collection()
        print('  !! No sweep angles received. Are the base stations on and visible?')
        return None

    angles = {bs_id: data[1] for bs_id, data in result.items()}
    counts = {bs_id + 1: data[0] for bs_id, data in result.items()}
    print(f'  visible base stations (ch: nr of samples): {counts}')
    if len(angles) < 2:
        print('  !! At least 2 base stations must be visible at the same time.')
        return None
    return LhCfPoseSample(angles_calibrated=angles)


def prompt_sample(cf, msg):
    while True:
        input(f'\n{msg}\n  -> Enter で計測開始 (Ctrl+C で中止) ')
        s = record_average_sample(cf)
        if s is not None:
            return s
        print('  再計測します。')


def record_space(cf, seconds):
    measurements = []
    seen = set()

    def cb(bs_id, angles):
        measurements.append(LhMeasurement(timestamp=time.time(), base_station_id=bs_id, angles=angles))
        seen.add(bs_id + 1)

    reader = LighthouseSweepAngleReader(cf, cb)
    reader.start()
    try:
        for remaining in range(seconds, 0, -1):
            print(f'\r  recording... {remaining:3d} s left, measurements: {len(measurements):6d}, '
                  f'seen ch: {sorted(seen)}   ', end='', flush=True)
            time.sleep(1.0)
    finally:
        reader.stop()
    print(f'\r  done: {len(measurements)} measurements, seen ch: {sorted(seen)}' + ' ' * 20)
    return measurements


# ----------------------------------------------------------------------------
# Estimation (same as cfclient EstimateGeometryThread)
# ----------------------------------------------------------------------------
def estimate_geometry(origin, x_axis, xy_plane, measurements, ref_dist):
    space = LighthouseSampleMatcher.match(measurements, min_nr_of_bs_in_match=2)
    print(f'  matched space samples (>=2 bs): {len(space)}')
    matched = [origin] + x_axis + xy_plane + space

    initial_guess, cleaned = LighthouseInitialEstimator.estimate(matched, LhDeck4SensorPositions.positions)
    print(f'  samples after outlier removal: {len(cleaned)} / {len(matched)}')
    solution = LighthouseGeometrySolver.solve(initial_guess, cleaned, LhDeck4SensorPositions.positions)
    if not solution.success:
        raise RuntimeError('No base station geometry solution could be found')

    s_x = 1
    s_xy = 1 + len(x_axis)
    origin_pos = solution.cf_poses[0].translation
    x_axis_pos = [p.translation for p in solution.cf_poses[s_x:s_x + len(x_axis)]]
    xy_plane_pos = [p.translation for p in solution.cf_poses[s_xy:s_xy + len(xy_plane)]]

    bs_aligned, transform = LighthouseSystemAligner.align(origin_pos, x_axis_pos, xy_plane_pos, solution.bs_poses)
    cf_aligned = [transform.rotate_translate_pose(p) for p in solution.cf_poses]
    bs_scaled, cf_scaled, scale = LighthouseSystemScaler.scale_fixed_point(
        bs_aligned, cf_aligned, [ref_dist, 0, 0], cf_aligned[1])

    info = solution.error_info
    if info:
        print(f"  solver error: mean {info['mean_error'] * 1000:.2f} mm, max {info['max_error'] * 1000:.2f} mm")
        for bs_id, e in sorted(info.get('bs', {}).items()):
            print(f"    ch{bs_id + 1}: mean {e['mean_error'] * 1000:.2f} mm, max {e['max_error'] * 1000:.2f} mm")
    print(f'  scale factor: {scale:.4f}')
    return bs_scaled, cf_scaled


def poses_to_geos(bs_poses):
    geos = {}
    for bs_id, pose in bs_poses.items():
        geo = LighthouseBsGeometry()
        geo.origin = pose.translation.tolist()
        geo.rotation_matrix = pose.rot_matrix.tolist()
        geo.valid = True
        geos[bs_id] = geo
    return geos


# ----------------------------------------------------------------------------
# CF memory helpers
# ----------------------------------------------------------------------------
def read_calibs(cf):
    done = Event()
    out = {}

    def cb(calibs):
        out.update(calibs)
        done.set()

    LighthouseMemHelper(cf).read_all_calibs(cb)
    done.wait(10.0)
    return {k: v for k, v in out.items() if v.valid}


def upload_geos(cf, geos):
    done = Event()
    ok = {}

    def cb(success):
        ok['v'] = success
        done.set()

    LighthouseConfigWriter(cf).write_and_store_config(cb, geos=geos)
    if not done.wait(15.0):
        return False
    try:
        cf.param.set_value('lighthouse.bsCalibReset', '1')
    except Exception:
        pass
    return ok.get('v', False)


def verify_position(cf, seconds=10):
    conf = LogConfig(name='pos', period_in_ms=200)
    for v in ('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z'):
        conf.add_variable(v, 'float')

    def cb(ts, d, lc):
        print(f"\r  x={d['stateEstimate.x']:+.3f}  y={d['stateEstimate.y']:+.3f}  "
              f"z={d['stateEstimate.z']:+.3f}   ", end='', flush=True)

    conf.data_received_cb.add_callback(cb)
    cf.log.add_config(conf)
    conf.start()
    time.sleep(seconds)
    conf.stop()
    print()


# ----------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description='Lighthouse base station geometry calibration (CLI)')
    ap.add_argument('--uri', default='radio://0/80/2M/E7E7E7E7E7')
    ap.add_argument('--ref-dist', type=float, default=1.0, help='origin -> x-axis sample distance [m]')
    ap.add_argument('--record-time', type=int, default=20, help='space sampling time [s]')
    ap.add_argument('--out', default='lighthouse_config.yaml', help='output system config yaml')
    ap.add_argument('--raw', default='lh_raw.pkl', help='file to save raw samples to')
    ap.add_argument('--from-raw', help='re-solve from a saved raw sample file (no sampling)')
    ap.add_argument('--system-type', type=int, choices=[1, 2],
                    help='set lighthouse.systemType before calibrating (1=V1, 2=V2)')
    ap.add_argument('--no-upload', action='store_true', help='do not write the result to the CF')
    ap.add_argument('--status-only', action='store_true', help='only print lighthouse status')
    args = ap.parse_args()

    logging.basicConfig(level=logging.ERROR)

    if args.from_raw and args.no_upload:
        with open(args.from_raw, 'rb') as f:
            raw = pickle.load(f)
        bs_poses, _ = estimate_geometry(raw['origin'], raw['x_axis'], raw['xy_plane'],
                                        raw['measurements'], raw['ref_dist'])
        print_result(bs_poses)
        LighthouseConfigFileManager.write(args.out, geos=poses_to_geos(bs_poses), calibs={})
        print(f'\nsaved: {args.out} (geometry only)')
        return

    cflib.crtp.init_drivers()
    with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache='./cache')) as scf:
        cf = scf.cf
        print(f'Connected: {args.uri}')
        if not check_deck_and_system(cf):
            sys.exit(1)
        if args.system_type is not None:
            cf.param.set_value('lighthouse.systemType', args.system_type)
            time.sleep(1.0)
            print(f'  lighthouse.systemType -> {args.system_type}')
        print('\n[Status]')
        if not show_status(cf) or args.status_only:
            return

        if args.from_raw:
            with open(args.from_raw, 'rb') as f:
                raw = pickle.load(f)
        else:
            raw = {'ref_dist': args.ref_dist}
            raw['origin'] = prompt_sample(
                cf, '[Step 1] CFを原点に置いてください（床置き、機首を+X方向に向ける）。')
            raw['x_axis'] = [prompt_sample(
                cf, f'[Step 2] CFを+X軸上、原点からちょうど {args.ref_dist} m の位置に置いてください。')]
            raw['xy_plane'] = []
            while True:
                raw['xy_plane'].append(prompt_sample(
                    cf, f"[Step 3] CFを床（XY平面）上、X軸上ではない位置に置いてください。"
                        f"（取得済み {len(raw['xy_plane'])} 点）"))
                if input('  さらにXY平面の点を追加しますか? [y/N] ').strip().lower() != 'y':
                    break
            input(f'\n[Step 4] Enter後 {args.record_time} 秒間、CFを手に持って飛行空間全体をゆっくり動かしてください。'
                  '\n  （高さも変える・全基地局が見えるように・センサーを手で隠さない）')
            raw['measurements'] = record_space(cf, args.record_time)
            with open(args.raw, 'wb') as f:
                pickle.dump(raw, f)
            print(f'  raw samples saved: {args.raw}')

        print('\n[Step 5] Estimating geometry...')
        bs_poses, _ = estimate_geometry(raw['origin'], raw['x_axis'], raw['xy_plane'],
                                        raw['measurements'], raw['ref_dist'])
        print_result(bs_poses)
        geos = poses_to_geos(bs_poses)

        calibs = read_calibs(cf)
        print(f'  calibration data read from CF for ch: {sorted(k + 1 for k in calibs)}')
        sys_type = int(cf.param.get_value('lighthouse.systemType'))
        LighthouseConfigFileManager.write(args.out, geos=geos, calibs=calibs, system_type=sys_type)
        print(f'  saved: {args.out}')

        if args.no_upload:
            return
        if input('\nこのジオメトリをCFに書き込み・永続化しますか? [y/N] ').strip().lower() != 'y':
            print('  書き込みをスキップしました（yamlは upload_config.py で後から書き込めます）。')
            return
        print('  uploading...', 'OK' if upload_geos(cf, geos) else 'FAILED')
        time.sleep(1.0)
        print('\n[Status after upload]')
        show_status(cf)
        print('\n[Verify] CFを動かして位置が正しいか確認してください (10 s)')
        verify_position(cf, 10)


def print_result(bs_poses):
    print('\n  Base station positions (x, y, z) [m]:')
    for bs_id, pose in sorted(bs_poses.items()):
        p = pose.translation
        print(f'    ch{bs_id + 1}: ({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f})')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\naborted')
