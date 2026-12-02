"""Isolated local PX4 process and HIL connection; context manager owns cleanup."""
import hashlib
import json
import math
import os
from pathlib import Path
import select
import shutil
import signal
import socket
import subprocess
import time
import struct
import mujoco
from collections import deque
from pymavlink.dialects.v20 import common as mavlink
from .build import DEFAULT_SOURCE, verify
from .bridge import ActuatorDecoder, SensorProducer

PARAMETER_DIRECTORY = (Path(__file__).with_name('profiles')
                       if __package__ == 'rm27_px4_sitl'
                       else Path(__file__).resolve().parents[3] / 'configs/px4')
NO_MAG_PROFILES = ('flow_no_mag', 'mtf_no_mag')

SOURCE_TIMESTAMPS = {
    'LOCAL_POSITION_NED': ('time_boot_ms', 'ms', 'px4_boot', 32),
    'ATTITUDE_QUATERNION': ('time_boot_ms', 'ms', 'px4_boot', 32),
    'DISTANCE_SENSOR': ('time_boot_ms', 'ms', 'px4_boot', 32),
    'ESTIMATOR_STATUS': ('time_usec', 'us', 'px4_time_usec_unverified_epoch', 64),
}

# Reviewed local SITL contracts leave checked-in profiles intact. Range aiding
# may only be disabled for declared EV-height experiments over changing terrain.
PARAMETER_OVERRIDE_BOUNDS = {'MC_YAW_P': (0., 5.), 'MC_YAW_TQ_CUTOFF': (0., 10.),
                             'EKF2_RNG_CTRL': (0., 0.)}

class Writer:
    def __init__(self, sock, address=None): self.sock,self.address=sock,address
    def write(self, data):
        return self.sock.sendto(data,self.address) if self.address else self.sock.sendall(data)


def allocator_parameters(plant):
    """Use the compiled physical rotor order and FLU-to-FRD wrench convention."""
    import numpy as np
    result={}
    for index,actuator in enumerate(plant.motors):
        site=int(plant.model.actuator_trnid[actuator,0])
        gear=np.asarray(plant.model.actuator_gear[actuator],float)
        if (int(plant.model.actuator_trntype[actuator])!=int(mujoco.mjtTrn.mjTRN_SITE)
                or plant.model.site_bodyid[site]!=plant.body
                or not np.allclose(gear[:5],[0,0,1,0,0],atol=1e-12)):
            raise ValueError('PX4 bridge requires body-mounted rotor sites and unit +Z force')
        position=np.asarray(plant.model.site_pos[site],float)*[1,-1,-1]
        if not np.isfinite(np.r_[position,gear]).all():
            raise ValueError('Nonfinite rotor geometry')
        for axis,value in zip('XYZ',position):
            result[f'CA_ROTOR{index}_P{axis}']=float(value)
        result[f'CA_ROTOR{index}_KM']=-float(gear[5])
    return result


class Runtime:
    def __init__(self, plant, output, instance=0, source=DEFAULT_SOURCE, profile='diagnostic',
                 *, parameter_overrides=None, actuator_recorder=None):
        if type(instance) is not int or not 0<=instance<=99: raise ValueError('instance must be 0..99')
        if actuator_recorder is not None and not callable(actuator_recorder):
            raise TypeError('actuator_recorder must be callable or None')
        self.actuator_recorder=actuator_recorder
        self.actuator_application_count=0
        overrides={} if parameter_overrides is None else parameter_overrides
        if not isinstance(overrides,dict) or set(overrides)-PARAMETER_OVERRIDE_BOUNDS.keys():
            raise ValueError('SITL parameter overrides allow only MC_YAW_P, MC_YAW_TQ_CUTOFF and EKF2_RNG_CTRL')
        for name,value in overrides.items():
            lo,hi=PARAMETER_OVERRIDE_BOUNDS[name]
            if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or not lo<=value<=hi:
                raise ValueError(f'SITL parameter override {name} must be finite in [{lo:g}, {hi:g}]')
        self.parameter_overrides=dict(overrides)
        self.plant,self.output,self.instance=plant,Path(output),instance
        self.source=verify(source); self.profile=profile
        # Derive the no-compass variants from the same controller baseline;
        # historical mtf also changes gains/timeouts, unrelated to this study.
        self.parameter_profile='flow' if profile in NO_MAG_PROFILES else profile
        self.binary=self.source/'build/px4_sitl_default/bin/px4'
        self.process=None; self.server=self.sim=self.api=self.log=None
        self.decoder=ActuatorDecoder()
        self.external_vision=profile not in ('flow','mtf',*NO_MAG_PROFILES)
        if profile in ('flow','mtf','combined',*NO_MAG_PROFILES):
            from .flow import FlowSensorProducer
            self.sensor=FlowSensorProducer(plant,magnetometer=profile not in NO_MAG_PROFILES,
                minimum_range_m=.08 if profile in ('mtf','mtf_no_mag') else .01,
                range_bounds_m=(.02,6.) if profile=='mtf_no_mag' else None)
            if profile=='combined':
                self.sensor.odometry=lambda:SensorProducer.odometry(self.sensor)
        else:self.sensor=SensorProducer(plant)
        self.sensor_configuration=dict(external_vision=self.external_vision,
            magnetometer_enabled=getattr(self.sensor,'magnetometer_enabled',False),
            optical_flow_minimum_range_m=getattr(self.sensor,'minimum_range_m',None),
            optical_flow_maximum_range_m=getattr(self.sensor,'maximum_range_m',None),
            distance_sensor_bounds_m=list(self.sensor.range_bounds_m or (.01,4.)),
            distance_sensor_validity=('raw ray within bounds before cm quantization; invalid quality=1 and max distance'
                if self.sensor.range_bounds_m else 'legacy numerical clipping; no hit=max distance'))
        self.last_odom=-1.; self.telemetry={}; self.parameters={}; self.events=[]
        self.sim_port=4560+instance; self.api_port=18000+instance*2; self.host_port=self.api_port+1
        self.system=instance+1; self.started=None
        self.pending=deque()
        self.telemetry_rates=dict(HEARTBEAT=5,LOCAL_POSITION_NED=50,
            ATTITUDE_QUATERNION=100,ESTIMATOR_STATUS=10,EXTENDED_SYS_STATE=10,
            DISTANCE_SENSOR=50)
        self.control_period=.004
        self.substeps=round(self.control_period/self.plant.model.opt.timestep)
        if abs(self.substeps*self.plant.model.opt.timestep-self.control_period)>1e-10:
            raise ValueError('Physics timestep must divide the 250 Hz HIL cycle')

    def __enter__(self):
        try:
            etc=self.output/'etc'; shutil.copytree(self.source/'build/px4_sitl_default/etc',etc,symlinks=False)
            params=json.loads((PARAMETER_DIRECTORY/f'{self.parameter_profile}.json').read_text())
            if self.profile in NO_MAG_PROFILES:
                params.update(SYS_HAS_MAG=0,EKF2_MAG_TYPE=5,SENS_FLOW_MINHGT=self.sensor.minimum_range_m)
            params.update(allocator_parameters(self.plant))
            mass=float(self.plant.model.body_mass[self.plant.body])
            import numpy as np
            maximum=float(np.asarray(self.plant.maximum).max())
            params['MPC_THR_HOVER']=mass*9.81/(4*maximum)
            params.update(self.parameter_overrides)
            airframe=etc/'init.d-posix/airframes/4999_rm27'
            airframe.write_text('. ${R}etc/init.d/rc.mc_defaults\n'+''.join(f'param set {k} {v}\n' for k,v in params.items()))
            startup=etc/'init.d-posix/px4-rc.mavlink'
            startup.write_text(f'mavlink start -x -u {self.api_port} -o {self.host_port} -t 127.0.0.1 -r 4000000 -m onboard\n'+''.join(f'mavlink stream -u {self.api_port} -r {rate} -s {name}\n' for name,rate in self.telemetry_rates.items()))
            (etc/'init.d-posix/px4-rc.mavlinksim').write_text(f'simulator_mavlink start -t 127.0.0.1 {self.sim_port}\n')
            self.expected=params
            self.server=socket.socket(); self.server.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
            self.server.bind(('127.0.0.1',self.sim_port)); self.server.listen(1); self.server.settimeout(30)
            self.api=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); self.api.bind(('127.0.0.1',self.host_port)); self.api.setblocking(False)
            self.mav=mavlink.MAVLink(Writer(self.api,('127.0.0.1',self.api_port)),srcSystem=255,srcComponent=191)
            self.api_parser=mavlink.MAVLink(None); self.api_parser.robust_parsing=True
            self.sim_parser=mavlink.MAVLink(None); self.sim_parser.robust_parsing=True
            env={k:v for k,v in os.environ.items() if not k.startswith('PX4_')}
            env.update(PX4_SYS_AUTOSTART='4999',PX4_SIM_MODEL='rm27',PX4_SIMULATOR='mavlink',PX4_SIM_HOST_ADDR='127.0.0.1')
            command=[str(self.binary),'-i',str(self.instance),'-d','-s',str(etc/'init.d-posix/rcS')]
            self.log=(self.output/'sitl.log').open('w')
            self.process=subprocess.Popen(command,cwd=self.output,env=env,stdin=subprocess.DEVNULL,stdout=self.log,stderr=subprocess.STDOUT,start_new_session=True)
            self.started=time.monotonic()
            self.sim,_=self.server.accept(); self.sim.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
            self.hil=mavlink.MAVLink(Writer(self.sim),srcSystem=255,srcComponent=51)
            (self.output/'launch.json').write_text(json.dumps({'command':command,'parameters':params,'parameter_overrides':self.parameter_overrides,'binary_sha256':hashlib.sha256(self.binary.read_bytes()).hexdigest(),'ports':{'sim':self.sim_port,'api':self.api_port,'host':self.host_port},'source':str(self.source),'profile':self.profile,'parameter_profile':self.parameter_profile,'sensor_configuration':self.sensor_configuration,'telemetry_rates_hz':self.telemetry_rates},indent=2))
            self.hil.send(self.sensor.hil_sensor())
            self.hil.send(self.sensor.distance_sensor())
            return self
        except BaseException:
            self.close(); raise

    def command(self, code, *values):
        self.mav.command_long_send(self.system,1,code,0,*(list(values)+[0.]*(7-len(values))))
    def mode(self, mode):
        if mode == 'LAND':
            self.land()
            return
        main,sub={'OFFBOARD':(6,0),'LAND':(4,6)}[mode]
        self.command(mavlink.MAV_CMD_DO_SET_MODE,1,main,sub)
    def land(self):
        """Request PX4's normal autonomous landing at the current position."""
        self.command(mavlink.MAV_CMD_NAV_LAND,0,0,0,float('nan'),float('nan'),float('nan'),float('nan'))
    def position(self, position, yaw=0., velocity=None, acceleration=None):
        velocity=[0.,0.,0.] if velocity is None else velocity
        mask=0b100111000000
        if acceleration is None:
            acceleration=[0.,0.,0.]
        else:
            mask &= ~(7 << 6)
        self.mav.set_position_target_local_ned_send(int(self.plant.data.time*1000),self.system,1,
            mavlink.MAV_FRAME_LOCAL_NED,mask,*position,*velocity,*acceleration,yaw,0)
    def heartbeat(self):
        self.mav.heartbeat_send(mavlink.MAV_TYPE_GCS,mavlink.MAV_AUTOPILOT_INVALID,0,0,0)

    def _accept_source_timestamp(self, msg, now):
        """Keep generated time separate from receipt time; reject replayed state.

        A reversed timestamp may be reordered traffic or a firmware reboot.
        Either requires a new Runtime instead of silently assigning a new clock
        epoch. 32-bit boot-millisecond rollover is accepted modulo 2**32.
        These fields establish ordering only, not a source-to-simulator clock
        relationship or the age of the measurement at receipt.
        """
        kind=msg.get_type()
        if kind not in SOURCE_TIMESTAMPS:return True
        field,unit,clock,bits=SOURCE_TIMESTAMPS[kind]
        streams=self.telemetry.setdefault('source_timing',{})
        state=streams.setdefault(kind,dict(timestamp_field=field,timestamp_unit=unit,
            clock_domain=clock,source_epoch=0,valid=False,accepted=False,
            last_accepted_source_timestamp=None,last_accepted_receipt_sim_time=None,
            duplicate_count=0,rejected_count=0,restart_required=False))
        stamp=getattr(msg,field,None)
        previous=state['last_accepted_source_timestamp']
        valid=type(stamp) is int and 0<=stamp<2**bits
        order='initial'
        if state['restart_required']:order='restart_required';valid=False
        elif not valid:order='invalid_timestamp'
        elif previous is not None:
            delta=(stamp-previous) % 2**32 if bits==32 else stamp-previous
            if delta==0:
                order='duplicate';valid=False;state['duplicate_count']+=1
            elif delta<0 or (bits==32 and delta>=2**31):
                order='reversed';valid=False;state['restart_required']=True
            else:order='wrap' if stamp<previous else 'forward'
        state.update(source_timestamp=stamp,receipt_sim_time=now,order=order,
                     valid=valid,accepted=valid)
        if valid:
            state.update(last_accepted_source_timestamp=stamp,
                         last_accepted_receipt_sim_time=now)
        else:state['rejected_count']+=1
        return valid

    def receive(self):
        messages=[]; now=float(self.plant.data.time)
        while select.select([self.api],[],[],0)[0]:
            raw,address=self.api.recvfrom(65536)
            if address[0]!='127.0.0.1': continue
            for msg in self.api_parser.parse_buffer(raw) or []:
                if msg.get_srcSystem()!=self.system or msg.get_srcComponent()!=1:continue
                messages.append(msg)
                kind=msg.get_type()
                if not self._accept_source_timestamp(msg,now):continue
                if kind=='HEARTBEAT':
                    main=(msg.custom_mode>>16)&255;sub=(msg.custom_mode>>24)&255
                    self.telemetry.update(armed=bool(msg.base_mode&128),mode='OFFBOARD' if main==6 else 'LAND' if main==4 and sub==6 else f'{main}:{sub}',heartbeat_time=now)
                elif kind=='LOCAL_POSITION_NED':
                    self.telemetry.update(local_position=[msg.x,msg.y,msg.z],local_velocity=[msg.vx,msg.vy,msg.vz],local_time=now)
                elif kind=='EXTENDED_SYS_STATE':self.telemetry.update(landed_state=msg.landed_state,landed_time=now)
                elif kind=='DISTANCE_SENSOR':self.telemetry.update(distance_m=float(msg.current_distance)*.01,distance_time=now)
                elif kind=='COMMAND_ACK':
                    self.telemetry.setdefault('command_ack',{})[msg.command]={'result':msg.result,'time':now}
                elif kind=='ESTIMATOR_STATUS':self.telemetry.update(estimator_flags=msg.flags,estimator_time=now)
                elif kind=='ATTITUDE_QUATERNION':self.telemetry.update(quaternion=[msg.q1,msg.q2,msg.q3,msg.q4],rates=[msg.rollspeed,msg.pitchspeed,msg.yawspeed],attitude_time=now)
                elif kind=='PARAM_VALUE':self.parameters[msg.param_id]=self.decode_param(msg)
        return messages

    @staticmethod
    def decode_param(msg):
        """Decode PX4's MAVLink parameter union, including integer bitcasts."""
        value = float(msg.param_value)
        typ = int(msg.param_type)
        if typ == mavlink.MAV_PARAM_TYPE_REAL32:
            return value
        raw = struct.pack('<f', value)
        if typ == mavlink.MAV_PARAM_TYPE_UINT8:return struct.unpack('<B', raw[:1])[0]
        if typ == mavlink.MAV_PARAM_TYPE_INT8:return struct.unpack('<b', raw[:1])[0]
        if typ == mavlink.MAV_PARAM_TYPE_UINT16:return struct.unpack('<H', raw[:2])[0]
        if typ == mavlink.MAV_PARAM_TYPE_INT16:return struct.unpack('<h', raw[:2])[0]
        if typ == mavlink.MAV_PARAM_TYPE_UINT32:return struct.unpack('<I', raw)[0]
        if typ == mavlink.MAV_PARAM_TYPE_INT32:return struct.unpack('<i', raw)[0]
        return value

    def step(self, timeout=5.):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            if self.process.poll() is not None:raise RuntimeError('PX4 exited; see sitl.log')
            now=float(self.plant.data.time)
            if self.external_vision and now-self.last_odom>=.02-1e-8:
                self.hil.send(self.sensor.odometry()); self.last_odom=now
            if not self.pending and not select.select([self.sim],[],[],.05)[0]:
                # Initial module startup requires clock progression before output exists.
                if self.decoder.frames==0:
                    self._apply_actuators([0.,0.,0.,0.]);self.hil.send(self.sensor.hil_sensor())
                continue
            if not self.pending:
                raw=self.sim.recv(65536)
                if not raw:raise RuntimeError('Simulator connection closed')
                self.pending.extend(msg for msg in self.sim_parser.parse_buffer(raw) or [] if msg.get_type()=='HIL_ACTUATOR_CONTROLS')
            if self.pending:
                msg=self.pending.popleft()
                controls=self.decoder.decode(msg)
                self._apply_actuators(controls, msg)
                self.hil.send(self.sensor.hil_sensor())
                self.hil.send(self.sensor.distance_sensor())
                if hasattr(self.sensor,'optical_flow'):
                    flow=self.sensor.optical_flow()
                    if flow is not None:self.hil.send(flow)
                return {'timestamp':float(self.plant.data.time),'actuator_time_usec':msg.time_usec,'controls':controls.tolist(),'state':self.plant.state(),'truth':self.plant.truth()}
        self.diagnostics()
        raise TimeoutError('PX4 actuator stream timed out')

    def diagnostics(self):
        with (self.output/'timeout-diagnostics.log').open('a') as log:
            for module,args in [('sensors',['status']),('ekf2',['status']),('mc_rate_control',['status']),
                                ('listener',['sensor_gyro','-n','1']),('listener',['sensor_combined','-n','1']),
                                ('listener',['actuator_motors','-n','1'])]:
                log.write('\n'+module+' '+str(args)+'\n');log.flush()
                try:subprocess.run([str(self.binary.parent/('px4-'+module)),'--instance',str(self.instance),*args],stdout=log,stderr=log,timeout=3)
                except subprocess.TimeoutExpired:log.write('diagnostic timeout\n')

    def _apply_actuators(self, controls, message=None):
        """Observe the applied interval without changing advance or its overrides.

        FC source time and host application boundaries are separate clocks.
        No receive timestamp or actuator state is inferred. A recorder failure
        propagates after the application, so incomplete capture cannot be hidden.
        """
        if self.actuator_recorder is None:
            return self.advance(controls)
        record=dict(application_index=self.actuator_application_count,
            source_kind='STARTUP_ZERO' if message is None else 'HIL_ACTUATOR_CONTROLS',
            source_time_usec=None if message is None else int(message.time_usec),
            source_system=None if message is None else message.get_srcSystem(),
            source_component=None if message is None else message.get_srcComponent(),
            source_message_sequence=None if message is None else message.get_seq(),
            source_mode=None if message is None else int(message.mode),
            source_flags=None if message is None else int(message.flags),
            controls_normalized=[float(value) for value in controls],
            apply_start_sim_s=float(self.plant.data.time),
            host_apply_start_monotonic_s=time.monotonic())
        self.advance(controls)
        record.update(apply_end_sim_s=float(self.plant.data.time),
                      host_apply_end_monotonic_s=time.monotonic())
        self.actuator_application_count+=1
        self.actuator_recorder(record)

    def advance(self, controls):
        # ContactPlant already advances two native 1 ms steps per invocation.
        if hasattr(self.plant,'fixture'):
            steps=2
        else:
            batch=getattr(self.plant,'step_normalized_batch',None)
            if batch is not None:return batch(controls,self.substeps)
            steps=self.substeps
        for _ in range(steps):self.plant.step_normalized(controls)

    def close(self):
        if self.process is not None and self.process.poll() is None:
            os.killpg(self.process.pid,signal.SIGTERM)
            try:self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid,signal.SIGKILL);self.process.wait(timeout=5)
        for sock in (self.sim,self.server,self.api):
            if sock is not None:sock.close()
        if self.log:self.log.close()
    def __exit__(self,*args):self.close()
