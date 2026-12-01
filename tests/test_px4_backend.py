"""PX4 contracts use native actuator order and sensor frames, never AP PWM order."""
import json
import xml.etree.ElementTree as ET
from pathlib import Path
import mujoco
import numpy as np
import pytest
from pymavlink.dialects.v20 import common as mavlink
from rm27.autopilot.px4.bridge import ActuatorDecoder, SensorProducer
from rm27.experiments.calibration import load_profile
from rm27.simulation.micro_plant import MicroPlant
from rm27.integration import drone, dock
from rm27.experiments.calibration import with_profile

ROOT=Path(__file__).resolve().parents[1]

def actuator(stamp, controls, *, armed=True, lockstep=True):
    return mavlink.MAVLink_hil_actuator_controls_message(
        stamp,list(controls)+[0.]*12,128 if armed else 0,1 if lockstep else 0)

def test_actuator_order_disarm_and_clock():
    d=ActuatorDecoder()
    np.testing.assert_array_equal(d.decode(actuator(1,[.1,.2,.3,.4])),[.1,.2,.3,.4])
    np.testing.assert_array_equal(d.decode(actuator(2,[.1,.2,.3,.4],armed=False)),[0,0,0,0])
    for message in [actuator(2,[.1,.2,.3,.4]),actuator(1,[.1,.2,.3,.4]),actuator(3,[.1,.2,.3,.4],lockstep=False),actuator(3,[np.nan,0,0,0])]:
        with pytest.raises(ValueError):d.decode(message)


@pytest.mark.parametrize('record_enabled', [False, True])
@pytest.mark.parametrize('batch_enabled', [False, True])
def test_runtime_records_every_applied_hil_interval_including_startup_without_changing_steps(
        tmp_path, monkeypatch, record_enabled, batch_enabled):
    from types import SimpleNamespace
    import rm27.autopilot.px4.runtime as module
    calls, records = [], []
    plant = SimpleNamespace(model=SimpleNamespace(opt=SimpleNamespace(timestep=.001)),
                            data=SimpleNamespace(time=0.))
    def step(controls):
        calls.append(list(controls))
        plant.data.time += .001
    plant.step_normalized = step
    batches, observations = [], []
    def batch(controls, steps):
        batches.append(steps)
        for _ in range(steps):step(controls)
    if batch_enabled:plant.step_normalized_batch = batch
    def observed(kind, value):
        observations.append((kind, plant.data.time))
        return value
    plant.state = lambda: observed('state', {'unchanged_state_return': True})
    plant.truth = lambda: observed('truth', {'offline_only': True})
    monkeypatch.setattr(module, 'verify', lambda source: tmp_path)
    runtime = module.Runtime(plant, tmp_path, profile='flow',
                             actuator_recorder=records.append if record_enabled else None)
    runtime.process = SimpleNamespace(poll=lambda: None)
    runtime.hil = SimpleNamespace(send=lambda message: None)
    runtime.sensor = SimpleNamespace(hil_sensor=lambda: observed('hil', None),
                                    distance_sensor=lambda: observed('range', None))
    encoder = mavlink.MAVLink(None, srcSystem=37, srcComponent=1)
    encoder.seq = 73
    raw = actuator(44_000, [.1, .2, .3, .4]).pack(encoder)
    encoder.seq = 74
    raw += actuator(48_000, [.2, .3, .4, .5], armed=False).pack(encoder)
    runtime.sim = SimpleNamespace(recv=lambda size: raw)
    runtime.sim_parser = mavlink.MAVLink(None)
    readiness = iter([([], [], []), ([runtime.sim], [], [])])
    monkeypatch.setattr(module.select, 'select', lambda *args: next(readiness))
    first, second = runtime.step(), runtime.step()
    np.testing.assert_allclose(calls, [[0.]*4]*4 + [[.1, .2, .3, .4]]*4 + [[0.]*4]*4)
    assert batches == ([4, 4, 4] if batch_enabled else [])
    assert [kind for kind, _ in observations] == ['hil', 'hil', 'range', 'state', 'truth',
                                                'hil', 'range', 'state', 'truth']
    np.testing.assert_allclose([stamp for _, stamp in observations], [.004] + [.008]*4 + [.012]*4)
    assert first['timestamp'] == pytest.approx(.008)
    assert second['timestamp'] == pytest.approx(.012)
    assert first['actuator_time_usec'] == 44_000
    assert second['state'] == {'unchanged_state_return': True}
    if not record_enabled:
        assert not records
        return
    assert [row['application_index'] for row in records] == [0, 1, 2]
    assert [row['source_kind'] for row in records] == ['STARTUP_ZERO'] + ['HIL_ACTUATOR_CONTROLS']*2
    assert [row['source_time_usec'] for row in records] == [None, 44_000, 48_000]
    assert [row['source_message_sequence'] for row in records] == [None, 73, 74]
    assert records[0]['source_system'] is None
    assert records[1]['source_system'] == 37 and records[1]['source_component'] == 1
    assert records[1]['source_mode'] == 128 and records[2]['source_mode'] == 0
    np.testing.assert_allclose([row['controls_normalized'] for row in records],
                               [[0.]*4, [.1, .2, .3, .4], [0.]*4])
    np.testing.assert_allclose([row['apply_start_sim_s'] for row in records], [0., .004, .008])
    np.testing.assert_allclose([row['apply_end_sim_s'] for row in records], [.004, .008, .012])
    assert all(row['host_apply_start_monotonic_s'] <= row['host_apply_end_monotonic_s'] for row in records)
    assert all('truth' not in row and 'state' not in row for row in records)


@pytest.mark.parametrize('batch_enabled', [False, True])
def test_actuator_recorder_failure_propagates_after_one_application_without_retry(tmp_path, monkeypatch, batch_enabled):
    from types import SimpleNamespace
    import rm27.autopilot.px4.runtime as module
    plant = SimpleNamespace(model=SimpleNamespace(opt=SimpleNamespace(timestep=.001)),
                            data=SimpleNamespace(time=0.))
    calls = []
    def step(controls):
        calls.append(list(controls))
        plant.data.time += .001
    def failed_recorder(record):
        assert record['apply_end_sim_s'] == plant.data.time
        raise OSError('injected disk error')
    plant.step_normalized = step
    if batch_enabled:
        plant.step_normalized_batch = lambda controls, steps: [step(controls) for _ in range(steps)]
    monkeypatch.setattr(module, 'verify', lambda source: tmp_path)
    runtime = module.Runtime(plant, tmp_path, profile='flow', actuator_recorder=failed_recorder)
    with pytest.raises(OSError, match='injected disk error'):
        runtime._apply_actuators([0.]*4)
    assert plant.data.time == .004 and len(calls) == 4
    assert runtime.actuator_application_count == 1


def test_runtime_keeps_fixture_and_per_substep_observers_outside_batch_dispatch():
    from types import SimpleNamespace
    from rm27.autopilot.px4.runtime import Runtime
    calls = []
    def unexpected_batch(*args):
        raise AssertionError('Per-substep observer must not use batch dispatch')
    plant = SimpleNamespace(fixture=False, step_normalized=lambda controls: calls.append('step'),
                            step_normalized_batch=unexpected_batch)
    runtime = Runtime.__new__(Runtime)
    runtime.plant, runtime.substeps = plant, 4
    runtime.advance([0.]*4)
    assert calls == ['step'] * 2
    del plant.fixture
    class ObserverRuntime(Runtime):
        def advance(self, controls):
            for _ in range(self.substeps):
                self.plant.step_normalized(controls)
                calls.append('observe')
    observer = ObserverRuntime.__new__(ObserverRuntime)
    observer.plant, observer.substeps, observer.actuator_recorder = plant, 4, None
    calls.clear()
    observer._apply_actuators([0.]*4)
    assert calls == ['step', 'observe'] * 4


def test_150g_profile_inertia_and_force():
    profile=load_profile(ROOT/'configs/dynamics_150g.json')
    assert profile['values']['mass_kg']==.15
    expected=(.15-.032)/12*np.array([.03**2+.02**2,.04**2+.02**2,.04**2+.03**2])+.008*np.array([4*.03**2,4*.03**2,8*.03**2])
    np.testing.assert_allclose(profile['values']['inertia_kg_m2'],expected)


@pytest.fixture
def px4_plant(tmp_path):
    root=ET.fromstring('<mujoco><option timestep=".002" integrator="RK4"/><asset/><worldbody/></mujoco>')
    body=ET.SubElement(root.find('worldbody'),'body',name='dock')
    for name,center,size in dock.boxes():
        ET.SubElement(body,'geom',name='rm27_dock_collision_'+name,type='box',pos=' '.join(map(str,center)),size=' '.join(map(str,size)))
    cfg=with_profile(json.loads((ROOT/'configs/drone.json').read_text()),ROOT/'configs/dynamics_150g.json')
    for i,(name,center) in enumerate(dock.slot_centers().items(),1):
        ET.SubElement(body,'site',name=name,pos=' '.join(map(str,center)))
        drone.add(root,f'drone_{i}',np.array(center)+[0,0,.021],[1,0,0,0],cfg)
    path=tmp_path/'scene.xml';ET.ElementTree(root).write(path,encoding='unicode')
    return MicroPlant(path,dynamics_profile=ROOT/'configs/dynamics_150g.json')

def test_physical_motor_order_and_isolation(px4_plant):
    p=px4_plant
    p.step_normalized([.1,.2,.3,.4])
    np.testing.assert_allclose(p.data.ctrl[p.motors],p.maximum*[.1,.2,.3,.4])
    np.testing.assert_array_equal(p.data.ctrl[4:],0)
    for bad in [[-.01,0,0,0],[float('nan'),0,0,0],[1,2,3]]:
        with pytest.raises(ValueError):p.step_normalized(bad)


def test_allocator_uses_compiled_sites_instead_of_old_30mm_geometry(px4_plant):
    from rm27.autopilot.px4.runtime import allocator_parameters
    p=px4_plant
    for i,actuator in enumerate(p.motors):
        site=p.model.actuator_trnid[actuator,0]
        p.model.site_pos[site,:2]*=.0275/.03
    values=allocator_parameters(p)
    for i,actuator in enumerate(p.motors):
        site=p.model.actuator_trnid[actuator,0]
        xyz=np.array([values[f'CA_ROTOR{i}_P{axis}'] for axis in 'XYZ'])
        np.testing.assert_allclose(xyz,p.model.site_pos[site]*[1,-1,-1])
        simulated_frd=np.array([p.model.site_pos[site,1],p.model.site_pos[site,0],-p.model.actuator_gear[actuator,5]])
        allocated_frd=np.cross(xyz,[0,0,-1])-values[f'CA_ROTOR{i}_KM']*np.array([0,0,-1])
        np.testing.assert_allclose(allocated_frd,simulated_frd)
        assert abs(values[f'CA_ROTOR{i}_PX'])==pytest.approx(.0275)


def test_allocator_rejects_non_unit_force_wrench(px4_plant):
    from rm27.autopilot.px4.runtime import allocator_parameters
    px4_plant.model.actuator_gear[px4_plant.motors[0],2]=2
    with pytest.raises(ValueError,match='unit'):
        allocator_parameters(px4_plant)

@pytest.mark.parametrize('disable_range_height', (False,True))
def test_local_sitl_overrides_are_copied_expected_and_leave_profile_unchanged(px4_plant,tmp_path,monkeypatch,disable_range_height):
    import rm27.autopilot.px4.runtime as module
    source=tmp_path/'firmware'
    (source/'build/px4_sitl_default/etc/init.d-posix/airframes').mkdir(parents=True)
    output=tmp_path/'run';output.mkdir()
    monkeypatch.setattr(module,'verify',lambda value:source)
    profile=(module.PARAMETER_DIRECTORY/'ekf.json').read_bytes()
    original=json.loads(profile)
    overrides=dict(MC_YAW_P=1.,MC_YAW_TQ_CUTOFF=10.)
    if disable_range_height:
        overrides['EKF2_RNG_CTRL']=0
    runtime=module.Runtime(px4_plant,output,instance=97,profile='ekf',parameter_overrides=overrides)
    overrides['MC_YAW_P']=4.
    overrides['EKF2_RNG_CTRL']=2
    def no_firmware_launch(*args,**kwargs):
        assert runtime.expected['MC_YAW_P']==1.
        assert runtime.expected['MC_YAW_TQ_CUTOFF']==10.
        assert runtime.expected['MC_YAWRATE_P']==original['MC_YAWRATE_P']
        assert runtime.expected['MC_YAWRATE_I']==original['MC_YAWRATE_I']
        assert runtime.expected['MPC_THR_HOVER']==pytest.approx(.15*9.81/(4*px4_plant.maximum.max()))
        generated=(output/'etc/init.d-posix/airframes/4999_rm27').read_text()
        assert 'param set MC_YAW_P 1.0\n' in generated
        assert 'param set MC_YAW_TQ_CUTOFF 10.0\n' in generated
        if disable_range_height:
            assert runtime.expected['EKF2_RNG_CTRL']==0
            assert 'param set EKF2_RNG_CTRL 0\n' in generated
        else:
            assert 'EKF2_RNG_CTRL' not in runtime.expected
            assert 'param set EKF2_RNG_CTRL' not in generated
        # Disabling fusion does not remove the physical scene range input
        # required by the land detector, or replace the EV source producer.
        assert runtime.external_vision
        assert runtime.sensor.distance_sensor().current_distance==2
        assert runtime.sensor.odometry().get_type()=='ODOMETRY'
        raise RuntimeError('Firmware launch deliberately blocked by test')
    monkeypatch.setattr(module.subprocess,'Popen',no_firmware_launch)
    with pytest.raises(RuntimeError,match='deliberately blocked'):
        runtime.__enter__()
    assert (module.PARAMETER_DIRECTORY/'ekf.json').read_bytes()==profile
    assert runtime.log.closed and runtime.server.fileno()==runtime.api.fileno()==-1


@pytest.mark.parametrize('profile,flow_minimum,range_bounds',
    [('flow_no_mag',.01,[.01,4.]),('mtf_no_mag',.08,[.02,6.])])
def test_no_compass_profiles_derive_same_flow_baseline(px4_plant,tmp_path,monkeypatch,profile,flow_minimum,range_bounds):
    import rm27.autopilot.px4.runtime as module
    source=tmp_path/'firmware'
    (source/'build/px4_sitl_default/etc/init.d-posix/airframes').mkdir(parents=True)
    output=tmp_path/'run';output.mkdir()
    monkeypatch.setattr(module,'verify',lambda value:source)
    original_bytes=(module.PARAMETER_DIRECTORY/'flow.json').read_bytes()
    original=json.loads(original_bytes)
    runtime=module.Runtime(px4_plant,output,instance=97,profile=profile)
    def no_firmware_launch(*args,**kwargs):
        expected=runtime.expected
        assert expected['SYS_HAS_MAG']==0 and expected['EKF2_MAG_TYPE']==5
        assert expected['EKF2_GPS_CTRL']==expected['EKF2_EV_CTRL']==0
        assert expected['EKF2_OF_CTRL']==1 and expected['EKF2_RNG_CTRL']==2
        assert expected['SENS_FLOW_MINHGT']==flow_minimum
        # Preserve the original controller and aiding-loss policy. Historical
        # mtf.json's unrelated integrator/timeout changes are not inherited.
        for key,value in original.items():
            if not key.startswith('CA_ROTOR') and key not in {'SYS_HAS_MAG','EKF2_MAG_TYPE','SENS_FLOW_MINHGT','MPC_THR_HOVER'}:
                assert expected[key]==value
        assert 'MPC_Z_VEL_I_ACC' not in expected and 'EKF2_NOAID_TOUT' not in expected
        assert runtime.parameter_profile=='flow' and not runtime.external_vision
        assert runtime.sensor_configuration['magnetometer_enabled'] is False
        assert runtime.sensor_configuration['optical_flow_minimum_range_m']==flow_minimum
        assert runtime.sensor_configuration['distance_sensor_bounds_m']==range_bounds
        message=runtime.sensor.hil_sensor()
        assert message.fields_updated & 0x1c0==0
        with pytest.raises(RuntimeError,match='forbidden'):
            runtime.sensor.odometry()
        generated=(output/'etc/init.d-posix/airframes/4999_rm27').read_text()
        assert 'param set SYS_HAS_MAG 0\n' in generated
        assert 'param set EKF2_MAG_TYPE 5\n' in generated
        assert f'param set SENS_FLOW_MINHGT {flow_minimum}\n' in generated
        raise RuntimeError('Firmware launch deliberately blocked by test')
    monkeypatch.setattr(module.subprocess,'Popen',no_firmware_launch)
    with pytest.raises(RuntimeError,match='deliberately blocked'):
        runtime.__enter__()
    assert (module.PARAMETER_DIRECTORY/'flow.json').read_bytes()==original_bytes
    assert runtime.log.closed and runtime.server.fileno()==runtime.api.fileno()==-1


@pytest.mark.parametrize('overrides', ({'SYS_HAS_MAG':1}, {'MC_YAW_P':float('nan')},
    {'MC_YAW_P':True}, {'MC_YAW_P':-1}, {'MC_YAW_P':5.1},
    {'MC_YAW_TQ_CUTOFF':10.1}, {'MC_YAW_TQ_CUTOFF':float('inf')},
    {'MC_YAW_TQ_CUTOFF':'10'}, [('MC_YAW_P',1.)],
    {'EKF2_RNG_CTRL':1}, {'EKF2_RNG_CTRL':2}, {'EKF2_RNG_CTRL':-1},
    {'EKF2_RNG_CTRL':False}, {'EKF2_RNG_CTRL':.1}))
def test_invalid_sitl_overrides_fail_before_source_or_output_access(tmp_path,monkeypatch,overrides):
    import rm27.autopilot.px4.runtime as module
    def unexpected_source_access(*args):pytest.fail('Invalid override reached firmware source verification')
    monkeypatch.setattr(module,'verify',unexpected_source_access)
    output=tmp_path/'not-created'
    with pytest.raises(ValueError,match='override'):
        module.Runtime(None,output,parameter_overrides=overrides)
    assert not output.exists()


def test_sensor_frame_and_message(px4_plant):
    plant=px4_plant
    sensor=SensorProducer(plant)
    msg=sensor.hil_sensor();odom=sensor.odometry();distance=sensor.distance_sensor()
    assert msg.get_type()=='HIL_SENSOR' and odom.get_type()=='ODOMETRY'
    assert distance.get_type()=='DISTANCE_SENSOR'
    assert distance.orientation==mavlink.MAV_SENSOR_ROTATION_PITCH_270
    assert distance.min_distance==1 and distance.max_distance==400 and distance.current_distance==2
    assert odom.frame_id==mavlink.MAV_FRAME_LOCAL_NED
    assert odom.child_frame_id==mavlink.MAV_FRAME_BODY_FRD
    np.testing.assert_allclose([msg.xacc,msg.yacc,msg.zacc],plant.state()['imu']['accel_body'],atol=.02)
    np.testing.assert_allclose([odom.q[0],odom.q[1],odom.q[2],odom.q[3]],plant.state()['quaternion'])


def test_distance_sensor_follows_scene_ray_and_has_explicit_no_hit(px4_plant):
    plant=px4_plant
    sensor=SensorProducer(plant)
    # The initial vehicle origin is 2 cm above the fixture dock floor.
    assert sensor.distance_sensor().current_distance==2
    assert set(plant.model.geom_group[plant.model.geom_bodyid==plant.body])=={5}

    # Move the same aircraft upward without changing its assigned slot origin;
    # a slot-relative height implementation would still report 2 cm.
    plant.data.qpos[plant.qa+2]+=.05
    mujoco.mj_forward(plant.model,plant.data)
    assert sensor.distance_sensor().current_distance==7

    # Outside the fixture dock there is no collision surface below the ray.
    # Parked vehicles are group-filtered and therefore cannot become a false
    # range return; no-hit is represented by the configured 4 m maximum.
    plant.data.qpos[plant.qa:plant.qa+3]+=[.5,0.,0.]
    mujoco.mj_forward(plant.model,plant.data)
    assert sensor.distance_sensor().current_distance==400


def test_pressure_group_and_integer_parameters(px4_plant):
    import struct
    from types import SimpleNamespace
    from rm27.autopilot.px4.runtime import Runtime
    msg=SensorProducer(px4_plant).hil_sensor()
    assert msg.fields_updated & 0x1a00 == 0x1a00
    assert msg.abs_pressure>900 and msg.temperature==20
    raw=struct.unpack('<f',struct.pack('<i',101))[0]
    assert Runtime.decode_param(SimpleNamespace(param_type=mavlink.MAV_PARAM_TYPE_INT32,param_value=raw))==101


def test_landing_contact_chatter_and_slot_gate():
    from rm27.autopilot.px4.flight import LandingMonitor
    monitor=LandingMonitor()
    monitor.check(1.,np.array([0,0,.02]),[{'force_N':1}])
    monitor.check(1.1,np.array([0,0,.0201]),[])
    monitor.check(1.4,np.array([0,0,.02]),[{'force_N':1}])
    with pytest.raises(RuntimeError,match='grace'):
        monitor.check(2.,np.array([0,0,.02]),[])
    with pytest.raises(RuntimeError,match='slot'):
        monitor.check(1.5,np.array([.008,0,.02]),[{'force_N':1}])


def test_land_requests_autonomous_landing_without_disarm():
    from rm27.autopilot.px4.runtime import Runtime
    runtime=Runtime.__new__(Runtime)
    calls=[]
    runtime.command=lambda code,*args:calls.append((code,args))
    runtime.mode('LAND')
    assert calls[0][0]==mavlink.MAV_CMD_NAV_LAND
    assert np.isnan(calls[0][1][3:]).all()


def test_px4_acceleration_feedforward_is_explicit():
    from types import SimpleNamespace
    from rm27.autopilot.px4.runtime import Runtime
    sent=[]
    r=Runtime.__new__(Runtime);r.system=1
    r.plant=SimpleNamespace(data=SimpleNamespace(time=1.))
    r.mav=SimpleNamespace(set_position_target_local_ned_send=lambda *args:sent.append(args))
    r.position([0,0,-1])
    assert sent[-1][4] & (7<<6) == 7<<6
    r.position([0,0,-1],acceleration=[1,0,-4])
    assert sent[-1][4] & (7<<6) == 0
    assert sent[-1][11:14] == (1,0,-4)


@pytest.fixture
def telemetry_runtime():
    import socket
    from types import SimpleNamespace
    from rm27.autopilot.px4.runtime import Runtime
    runtime=Runtime.__new__(Runtime)
    runtime.system=1;runtime.telemetry={};runtime.parameters={}
    runtime.plant=SimpleNamespace(data=SimpleNamespace(time=10.))
    runtime.api=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    runtime.api.bind(('127.0.0.1',0));runtime.api.setblocking(False)
    runtime.api_parser=mavlink.MAVLink(None)
    sender=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    encoder=mavlink.MAVLink(None,srcSystem=1,srcComponent=1)
    def deliver(message,receipt):
        runtime.plant.data.time=receipt
        sender.sendto(message.pack(encoder),runtime.api.getsockname())
        return runtime.receive()
    yield runtime,deliver
    sender.close();runtime.api.close()


def test_received_telemetry_uses_source_order_without_refreshing_replayed_state(telemetry_runtime):
    runtime,deliver=telemetry_runtime
    position=lambda stamp,x:mavlink.MAVLink_local_position_ned_message(stamp,x,2.,3.,.1,.2,.3)
    assert len(deliver(position(1000,1.),10.))==1
    assert runtime.telemetry['local_time']==10.
    state=runtime.telemetry['source_timing']['LOCAL_POSITION_NED']
    assert state['valid'] and state['order']=='initial'
    assert state['clock_domain']=='px4_boot' and state['source_timestamp']==1000
    assert state['receipt_sim_time']==10.  # An unrelated clock, never subtracted.
    deliver(position(1000,99.),20.)
    assert runtime.telemetry['local_position'][0]==1. and runtime.telemetry['local_time']==10.
    assert not state['valid'] and state['order']=='duplicate' and state['duplicate_count']==1
    assert state['last_accepted_source_timestamp']==1000
    assert state['last_accepted_receipt_sim_time']==10.
    deliver(position(1020,2.),20.1)
    assert state['valid'] and state['order']=='forward'
    assert runtime.telemetry['local_position'][0]==2.
    deliver(position(10,3.),20.2)
    assert not state['valid'] and state['order']=='reversed' and state['restart_required']
    assert runtime.telemetry['local_time']==20.1
    deliver(position(1040,4.),20.3)
    assert not state['valid'] and state['order']=='restart_required'
    assert state['rejected_count']==3 and runtime.telemetry['local_position'][0]==2.


def test_received_telemetry_streams_and_rollover_preserve_timestamp_provenance(telemetry_runtime):
    runtime,deliver=telemetry_runtime
    attitude=lambda stamp:mavlink.MAVLink_attitude_quaternion_message(stamp,1.,0.,0.,0.,0.,0.,0.)
    deliver(attitude(2**32-10),10.)
    deliver(attitude(5),10.02)
    state=runtime.telemetry['source_timing']['ATTITUDE_QUATERNION']
    assert state['valid'] and state['order']=='wrap' and not state['restart_required']
    distance=lambda stamp:mavlink.MAVLink_distance_sensor_message(stamp,1,400,100,0,0,25,0)
    deliver(distance(4),10.03)
    assert runtime.telemetry['source_timing']['DISTANCE_SENSOR']['order']=='initial'
    assert runtime.telemetry['distance_m']==1.
    deliver(distance(4),11.)
    assert runtime.telemetry['distance_time']==10.03
    estimator=lambda stamp:mavlink.MAVLink_estimator_status_message(stamp,831,0.,0.,0.,0.,0.,0.,0.,0.)
    deliver(estimator(1_000_000),11.1)
    est=runtime.telemetry['source_timing']['ESTIMATOR_STATUS']
    assert est['timestamp_field']=='time_usec' and est['timestamp_unit']=='us'
    assert est['clock_domain']=='px4_time_usec_unverified_epoch'
    deliver(estimator(999_999),11.2)
    assert est['restart_required'] and runtime.telemetry['estimator_time']==11.1
    assert state['valid']  # A different stream cannot refresh or invalidate it.


def test_px4_restores_user_mode_after_auto_disarm():
    from rm27.autopilot.px4.flight import confirm_auto_disarm
    telemetry={'armed':False,'mode':'OFFBOARD','landed_state':mavlink.MAV_LANDED_STATE_ON_GROUND,
               'landed_time':10.,'command_ack':{mavlink.MAV_CMD_NAV_LAND:{'result':mavlink.MAV_RESULT_ACCEPTED}}}
    confirm_auto_disarm(telemetry,10.1,True)
    for invalid in [dict(telemetry,armed=True),dict(telemetry,landed_state=2),dict(telemetry,landed_time=9.),dict(telemetry,command_ack={})]:
        with pytest.raises(RuntimeError):confirm_auto_disarm(invalid,10.1,True)


def test_px4_policy_adapter_keeps_force_and_frame_contract():
    from types import SimpleNamespace
    from rm27.autopilot.px4.control import ForceMapping, PX4Adapter, PX4PolicyAdapter
    from rm27.experiments.aggressive_contact.teacher_interface import RateThrust
    class Policy:
        def infer(self, observation, timestamp):
            assert observation=='registered-estimate' and timestamp==2.
            return RateThrust(np.array([1.,2.,3.]),2.)
    class Mav:
        def set_attitude_target_send(self, **fields):self.fields=fields
    runtime=SimpleNamespace(mav=Mav())
    adapter=PX4PolicyAdapter(Policy(),PX4Adapter(ForceMapping(4.)))
    action=adapter.send(runtime,'registered-estimate',2.)
    np.testing.assert_allclose(action.body_rates_flu_rad_s,[1.,2.,3.])
    np.testing.assert_allclose([runtime.mav.fields['body_roll_rate'],runtime.mav.fields['body_pitch_rate'],runtime.mav.fields['body_yaw_rate']],[1.,-2.,-3.])
    assert runtime.mav.fields['thrust']==.5


def test_route_deadline_is_explicitly_configurable(tmp_path):
    from rm27.experiments.route_experiment import RouteExperiment
    mission=json.loads((ROOT/'configs/px4_corridor_mission.json').read_text())
    assert mission['physics_deadline_s']==260.


def test_odometry_adapter_requires_qualified_metric_contract():
    from rm27.autopilot.px4.odometry import OdometryAdapter, Registration
    from rm27.perception.vision.localization import LocalizationEstimate, TimestampEvidence, TrackingState, ScaleState
    stamp=lambda value: TimestampEvidence(value,'ns','vio','PUBLISH','VERIFIED')
    covariance=np.eye(6).tolist()
    quality={'flight_qualified':True,'pose_covariance':covariance,'velocity_covariance':covariance}
    def estimate(source,epoch=0,**changes):
        values=dict(source_time=stamp(source),publish_time=stamp(source+1_000_000),parent_frame='map',child_frame='body',
                    translation=(1.,2.,3.),orientation_wxyz=(1.,0.,0.,0.),tracking_state=TrackingState.TRACKING,
                    valid=True,initialized=True,relocalizing=False,localization_epoch=epoch,scale_state=ScaleState.METRIC,
                    translation_unit='m',velocity_unit='m/s',velocity=(.1,.2,.3),velocity_frame='map',quality=quality)
        values.update(changes);return LocalizationEstimate(**values)
    identity=tuple(tuple(float(v) for v in row) for row in np.eye(3))
    registration=Registration('map','body','vio',identity,(0.,0.,0.),identity)
    adapter=OdometryAdapter(registration)
    first=adapter.packet(estimate(1_000_000_000),1_020_000_000)
    assert first.get_type()=='ODOMETRY' and first.frame_id==mavlink.MAV_FRAME_LOCAL_NED
    assert first.reset_counter==0
    second=adapter.packet(estimate(1_040_000_000,epoch=1),1_060_000_000)
    assert second.reset_counter==1
    with pytest.raises(ValueError,match='qualification'):
        adapter.packet(estimate(1_080_000_000,epoch=1,quality={}),1_100_000_000)
