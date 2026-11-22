"""Bounded recorded-PCM beacon analysis; no device, playback or motion APIs.

USB angles are diagnostic candidates, never speech-gated or motion authority.
A chirp angular response is NOT established by a VAD flag or transcription.
"""
import hashlib
import math
import wave
from pathlib import Path

import numpy as np


def read_pcm(path):
    if Path(path).stat().st_size>8*1024*1024:raise ValueError("bounded_PCM_required")
    with wave.open(str(path),'rb')as f:
        if f.getsampwidth()!=2 or f.getnchannels()not in (1,2,6):raise ValueError("S16_PCM_required")
        rate=f.getframerate();channels=f.getnchannels();raw=f.readframes(f.getnframes())
    if rate not in (16000,22050,48000):raise ValueError("unsupported_sample_rate")
    return np.frombuffer(raw,dtype='<i2').reshape(-1,channels).astype(float),rate


def measure_generated(path, *, tone_offset_frames=0):
    """Measure stored samples, not requested settings. Exact silence defines OFF."""
    pcm,rate=read_pcm(path);x=pcm[tone_offset_frames:,0];n=len(x)
    # Every sine zero crossing is not an OFF interval. Analyze 10ms blocks.
    block=rate//100
    if n%block:raise ValueError("partial_beacon_block")
    rms=np.sqrt(np.mean(x.reshape(-1,block)**2,axis=1));active=rms>1
    edges=np.diff(np.r_[False,active,False].astype(int));starts=np.flatnonzero(edges==1);ends=np.flatnonzero(edges==-1)
    on=[(int(a*block),int(b*block))for a,b in zip(starts,ends)]
    sweeps=[]
    for a,b in on:
        v=x[a:b];nz=np.flatnonzero(v!=0)
        crosses=np.flatnonzero(np.signbit(v[nz[:-1]])!=np.signbit(v[nz[1:]]))
        lo=nz[crosses];hi=nz[crosses+1]
        times=(lo+(hi-lo)*abs(v[lo])/(abs(v[lo])+abs(v[hi])))/rate
        if len(times)<10:raise ValueError("chirp_zero_crossings_missing")
        # Phase indices follow observed sign changes, independent of requested
        # frequency. A quadratic phase fit measures the linear sweep endpoints.
        phases=np.arange(1,len(times)+1)*np.pi
        c=np.polyfit(times,phases,2);residual=phases-np.polyval(c,times)
        sweeps.append(dict(start_hz=float(c[1]/(2*np.pi)),
            end_hz=float((2*c[0]*(b-a)/rate+c[1])/(2*np.pi)),
            slope_hz_per_second=float(c[0]/np.pi),zero_crossings=len(times),
            phase_fit_RMS_radians=float(np.sqrt(np.mean(residual**2)))))
    return dict(sample_rate_hz=rate,channels=pcm.shape[1],pulse_count=len(on),chirp_count=len(on),
        on_seconds=[(b-a)/rate for a,b in on],
        off_seconds=[((on[i+1][0]if i+1<len(on)else n)-b)/rate for i,(a,b)in enumerate(on)],
        measured_sweeps=sweeps,peak_counts=float(abs(x).max()),peak_dBFS=float(20*np.log10(abs(x).max()/32767)),
        rms_counts=float(np.sqrt(np.mean(x*x))),on_rms_counts=[float(np.sqrt(np.mean(x[a:b]**2)))for a,b in on],
        clipped_samples=int(np.sum(abs(x)>=32767)),total_seconds=n/rate,
        file_sha256=hashlib.sha256(Path(path).read_bytes()).hexdigest())


def detect_beacon(path):
    """Find a unique three-chirp 700->3000Hz sequence in actual recorded PCM.

    A speech-like spectral peak alone never qualifies. Each half-second event
    must have a coherent rising ridge covering the full band, followed by quiet
    relative to that event. Receiver timing uncertainty is retained explicitly.
    """
    pcm,rate=read_pcm(path);window=round(rate*.02);hop=round(rate*.01)
    channels=range(2,6)if pcm.shape[1]==6 else range(pcm.shape[1]);candidates=[];diagnostics=[]
    taper=np.hanning(window);freq=np.fft.rfftfreq(window,1/rate);search=np.flatnonzero((freq>=550)&(freq<=3250))
    for channel in channels:
        x=pcm[:,channel];rows=[]
        for a in range(0,len(x)-window+1,hop):
            v=x[a:a+window];v=v-v.mean();spec=abs(np.fft.rfft(v*taper))**2;k=int(search[np.argmax(spec[search])]);power=float(spec.sum())
            log=np.log(spec+1e-30);den=log[k-1]-2*log[k]+log[k+1]
            shift=.5*(log[k-1]-log[k+1])/den if den else 0.
            peak=(k+float(np.clip(shift,-.5,.5)))*rate/window
            purity=float(spec[abs(freq-peak)<=150].sum())/(power+1e-30)
            rows.append(((a+window/2)/rate,peak,float(np.sqrt(np.mean(v*v))),purity))
        if len(rows)<50:continue
        values=np.asarray(rows);floor=max(20.,float(np.percentile(values[:,2],20))*1.5);events=[]
        for i in range(len(rows)-49):
            segment=values[i:i+50];good=(segment[:,2]>=floor)&(segment[:,3]>=.55)
            start=segment[0,0]-.01;times=segment[:,0]-start
            # Match the known sweep ridge; a competing narrow-band peak is
            # not part of its fit. Still require 45/50 frames and the original
            # slope/endpoints/residual/gap tests, rather than loosening them.
            good &= abs(segment[:,1]-(700+4600*times))<=150
            if good.sum()<45:continue
            slope,intercept=np.polyfit(times[good],segment[good,1],1)
            rmse=float(np.sqrt(np.mean((segment[good,1]-(slope*times[good]+intercept))**2)))
            end_frequency=float(intercept+slope*.5)
            if not (4200<=slope<=5000 and 600<=intercept<=850 and 2850<=end_frequency<=3150 and rmse<=40):continue
            score=rmse+.1*abs(intercept-700)+.1*abs(end_frequency-3000)+(50-good.sum())
            events.append(dict(start_seconds=float(start),end_seconds=float(start+.5),on_seconds=.5,
                start_frequency_hz=float(intercept),end_frequency_hz=end_frequency,
                frequency_slope_hz_per_second=float(slope),ridge_RMS_error_hz=rmse,
                qualified_frames=int(good.sum()),score=float(score)))
        # Multiple nearby fit windows are the same chirp; choose the complete
        # 700->3000 signature, never an arbitrary late portion of a sweep.
        clusters=[]
        for event in events:
            if clusters and event['start_seconds']-clusters[-1][-1]['start_seconds']<.15:clusters[-1].append(event)
            else:clusters.append([event])
        chirps=[min(group,key=lambda row:row['score'])for group in clusters];patterns=[]
        for i in range(len(chirps)-2):
            group=chirps[i:i+3];gaps=[group[j+1]['start_seconds']-group[j]['end_seconds']for j in (0,1)]
            if not all(.42<=gap<=.58 for gap in gaps)or len(x)/rate-group[-1]['end_seconds']<.40:continue
            quiet=[]
            for chirp in group:
                a=round((chirp['end_seconds']+.05)*rate);b=round((chirp['end_seconds']+.40)*rate)
                c=round((chirp['start_seconds']+.05)*rate);d=round((chirp['end_seconds']-.05)*rate)
                on=float(np.sqrt(np.mean(x[c:d]**2)));off=float(np.sqrt(np.mean(x[a:b]**2)))
                quiet.append(off/max(on,1.))
            if all(q<.5 for q in quiet):patterns.append((group,quiet))
        diagnostics.append(dict(channel=channel+1,candidate_chirps=len(chirps),patterns=len(patterns),noise_rejection_RMS_floor=floor))
        if len(patterns)==1:candidates.append((channel,*patterns[0]))
    if not candidates:return dict(detected=False,reason='three_rising_chirp_pattern_not_found',channels=diagnostics,pulses=[],chirps=[])
    best=min(candidates,key=lambda row:sum(v['score']for v in row[1]));group=best[1]
    if any(abs(c[1][0]['start_seconds']-group[0]['start_seconds'])>.05 for c in candidates):return dict(detected=False,reason='ambiguous_beacon_windows',channels=diagnostics,pulses=[],chirps=[])
    return dict(detected=True,signature='three_rising_700_3000Hz_chirps',selected_channel=best[0]+1,
        pulses=group,chirps=group,off_to_on_RMS_ratios=best[2],timing_uncertainty_seconds=.03,
        channels=diagnostics,speech_used_for_direction=False,
        source_authentication='coordinated_one_transmitter_pattern_only_not_cryptographic')


def _direct_beam_windows(detection, capture, calibration, lower, upper):
    """Associate read-only free-running beam/energy reads with recorded sweeps.

    Processed DOA_VALUE and fixed beam angles are retained separately; neither
    establishes a new chirp bearing. No hardware/DSP measurement clock is claimed.
    """
    windows=[]
    for index,pulse in enumerate(detection['pulses'],1):
        start,end=pulse['start_seconds'],pulse['end_seconds'];margin=detection['timing_uncertainty_seconds']
        row=dict(index=index,on=[],off=[],energy_on=[],energy_off=[])
        for sample in capture.get('direction_observations')or[]:
            if (sample.get('source_boot_id')!=capture.get('source_boot_id')
                    or sample.get('serial')!=capture.get('device_serial')
                    or sample.get('authorization_window_verified')is not True
                    or sample.get('playback_active')is not False):continue
            stamp=sample.get('sample_monotonic_ns');duration=sample.get('control_duration_ms')
            earliest=sample.get('authorization_earliest_monotonic_ns');latest=sample.get('authorization_latest_monotonic_ns')
            if (type(stamp)is not int or type(duration)not in(int,float)or not math.isfinite(duration)
                    or not 0<=duration<=250 or not all(type(v)is int for v in(earliest,latest))or not 0<earliest<=latest):continue
            for name in ('AEC_AZIMUTH_VALUES','AEC_SPENERGY_VALUES'):
                field=(sample.get('beam_reads')or{}).get(name)or{}
                a,b=field.get('host_start_ns'),field.get('host_end_ns');values=field.get('values')
                if (field.get('command')!=name or field.get('valid_transport')is not True
                        or field.get('declared_type')!=('radians'if name=='AEC_AZIMUTH_VALUES'else'float')
                        or not isinstance(values,list)or len(values)!=4
                        or type(values[2])not in(int,float)or not math.isfinite(values[2])
                        or not all(type(v)is int for v in(a,b))or not stamp-duration*1e6<=a<=b<=stamp):continue
                phase=('on'if (a-upper)/1e9>=start+margin and(b-lower)/1e9<=end-margin
                    else'off'if(a-upper)/1e9>=end+margin and(b-lower)/1e9<=end+.5-margin else None)
                if phase is None:continue
                record=dict(robot_id=sample.get('robot_id'),serial=sample['serial'],source_boot_id=sample['source_boot_id'],
                    field=name,field_index=2,raw_value=values[2],read_started_monotonic_ns=a,read_ended_monotonic_ns=b,
                    authorization_earliest_monotonic_ns=earliest,authorization_latest_monotonic_ns=latest)
                if name=='AEC_AZIMUTH_VALUES':
                    if not 0<=values[2]<2*math.pi+1e-5:continue
                    record['relative_clockwise_degrees']=(calibration.clockwise_sign*(math.degrees(values[2])-calibration.front_raw_degrees))%360
                elif values[2]<0:continue
                row[phase if name=='AEC_AZIMUTH_VALUES'else'energy_'+phase].append(record)
        windows.append(row)
    return windows


def associate_pulse_direction(path,capture,calibration):
    detection=detect_beacon(path);result=dict(detection=detection,pulses=[],status='DIRECTION_UNVERIFIED',
        chirp_direction_validated=False,motion_eligible=False,speech_VAD_selection_used=False,USB_angle_source="DOA_VALUE; DSP source age and chirp validity unknown",
        limitation='USB DSP source time and chirp response unverified; repeatability is not angular accuracy')
    if not detection.get('detected'):return result
    lower=capture.get('capture_started_monotonic_ns');upper=capture.get('pcm_running_observed_monotonic_ns');end=capture.get('capture_ended_monotonic_ns')
    rate=capture.get('sample_rate_hz');frames=capture.get('frames');boot=capture.get('source_boot_id')
    if not all(type(v)is int and v>0 for v in (lower,upper,end,rate,frames))or not lower<=upper<end or not boot:return dict(result,timing_error='capture_clock_provenance_missing')
    upper=min(upper,end-int(frames/rate*1e9))
    if upper<lower:return dict(result,timing_error='capture_time_bounds_inconsistent')
    result['PCM_zero_bounds_monotonic_ns']=[lower,upper]
    result['direct_beam_windows']=_direct_beam_windows(detection,capture,calibration,lower,upper)
    observations=capture.get('direction_observations')or[]
    for index,pulse in enumerate(detection['pulses']):
        reads=[];margin=detection['timing_uncertainty_seconds'];a=pulse['start_seconds']+margin;b=pulse['end_seconds']-margin
        for sample in observations:
            stamp=sample.get('sample_monotonic_ns');duration=sample.get('control_duration_ms');raw=sample.get('raw_degrees')
            if (sample.get('source_boot_id')!=boot or sample.get('serial')!=capture.get('device_serial')or sample.get('playback_active')is not False
                or sample.get('authorization_window_verified')is not True or type(stamp)is not int or type(duration)not in(int,float)
                or not math.isfinite(duration)or not 0<=duration<=250 or type(raw)is not int or not 0<=raw<360):continue
            # Entire USB read and possible PCM start bracket inside one ON.
            if (stamp-duration*1e6-upper)/1e9>=a and (stamp-lower)/1e9<=b:
                reads.append(dict(sample,relative_clockwise_degrees=(calibration.clockwise_sign*(raw-calibration.front_raw_degrees))%360))
        row=dict(index=index+1,**pulse,raw_USB_observations=reads,count=len(reads),valid_for_motion=False)
        if reads:
            angles=[r['relative_clockwise_degrees']for r in reads];z=sum(complex(math.cos(math.radians(v)),math.sin(math.radians(v)))for v in angles)/len(angles)
            row.update(candidate_relative_clockwise_degrees=math.degrees(math.atan2(z.imag,z.real))%360,circular_concentration=abs(z))
        result['pulses'].append(row)
    allreads=[r for p in result['pulses']for r in p['raw_USB_observations']]
    if all(p['count']>=2 for p in result['pulses']):
        angles=[r['relative_clockwise_degrees']for r in allreads];z=sum(complex(math.cos(math.radians(v)),math.sin(math.radians(v)))for v in angles)/len(angles)
        result.update(candidate_relative_clockwise_degrees=math.degrees(math.atan2(z.imag,z.real))%360,circular_concentration=abs(z),status='CHIRP_ASSOCIATED_USB_CANDIDATE_UNVERIFIED')
    return result


def received_chirp_beacon(association, capture, *, robot_id, device_serial,
        ready_event, client_started_ns, client_ready_ns, window):
    """Prove received pattern/authorized time, independently of USB bearing.

    Reuse the actual PCM detector. Map receiver durations through the existing
    ready-exchange bracket; never compare unrelated host monotonic epochs.
    This permits only a bounded UNKNOWN-direction camera search, not steering
    toward an unverified acoustic bearing or any forward approach.
    """
    invalid=dict(status='UNVERIFIED',source='three_chirp_received_PCM',
        direction='UNKNOWN',motion_eligible=False)
    try:
        detection=association['detection'];pulses=detection['pulses']
        lower,upper=association['PCM_zero_bounds_monotonic_ns']
        remote=ready_event['pcm_running_observed_monotonic_ns']
        start,end=window['start_monotonic_ns'],window['end_monotonic_ns']
        digest=capture['WAV_sha256'];margin=detection['timing_uncertainty_seconds']
        if (detection.get('detected')is not True
                or detection.get('signature')!='three_rising_700_3000Hz_chirps'
                or detection.get('speech_used_for_direction')is not False or len(pulses)!=3
                or capture.get('device_serial')!=device_serial or not capture.get('source_boot_id')
                or ready_event.get('source_boot_id')!=capture['source_boot_id']
                or ready_event.get('source_host')!=capture.get('source_host')
                or capture.get('source_host')!=('jackie'if robot_id=='jackie'else'minipupperv2')
                or robot_id not in('mayday','jackie')
                or not isinstance(digest,str)or len(digest)!=64 or any(c not in'0123456789abcdef'for c in digest)
                or not all(type(v)is int for v in(lower,upper,remote,client_started_ns,client_ready_ns,start,end))
                or not 0<lower<=upper<=remote or not 0<start<end
                or not 0<client_started_ns<=client_ready_ns
                or type(margin)not in(int,float)or not 0<margin<.1):return invalid
        for i,p in enumerate(pulses):
            a,b=p['start_seconds'],p['end_seconds']
            if (not all(type(v)in(int,float)and math.isfinite(v)for v in(a,b))
                    or a<0 or not .49<=b-a<=.51
                    or i and not .42<=a-pulses[i-1]['end_seconds']<=.58):return invalid
        earliest=client_started_ns+(lower-remote)+math.floor((pulses[0]['start_seconds']-margin)*1e9)
        latest=client_ready_ns+(upper-remote)+math.ceil((pulses[-1]['end_seconds']+margin)*1e9)
        if not start<=earliest<=latest<=end:return invalid
        return dict(invalid,status='VERIFIED_BEACON',fresh_at_capture=True,
            detected_chirp_count=3,signature=detection['signature'],speech_used_for_direction=False,
            receiver_robot_id=robot_id,receiver_boot_id=capture['source_boot_id'],device_serial=device_serial,
            capture_id=robot_id+':'+digest,observed_earliest_monotonic_ns=earliest,
            observed_latest_monotonic_ns=latest,
            source_authentication='coordinated_one_transmitter_pattern_only_not_cryptographic')
    except (KeyError,TypeError,ValueError,AttributeError,OverflowError):return invalid


def select_chirp_sector(association, capture, calibration, *, robot_id, device_serial):
    """A coarse initial hint from any qualified chirp in the detected three-chirp beacon.

    The thresholds match the existing coarse audio policy (R>=.9, arc<=60).
    Require the free-running beam plus chirp-linked ON/OFF energy, not a held
    speech-selected angle. No expected placement or last/nearest-angle selection.
    """
    result=dict(status='UNVERIFIED',sector=None,motion_eligible=False,
        source='three_chirp_ON_USB',precise_bearing_verified=False,
        uncertainty_half_width_degrees=45,fresh_at_capture=False,detected_chirp_count=0,
        direction_acceptance='at_least_one_qualified_chirp')
    per=[];unqualified=[]
    def reject(reason):return dict(result,reason=reason,per_chirp=per,
        qualified_chirp_count=len(per),qualified_chirp_indices=[row['index']for row in per],
        unqualified_chirps=unqualified)
    try:
        detection=association['detection'];pulses=association['pulses']
        lower,upper=association['PCM_zero_bounds_monotonic_ns']
        if (detection.get('detected')is not True or detection.get('signature')!='three_rising_700_3000Hz_chirps'
                or detection.get('speech_used_for_direction')is not False
                or len(detection['pulses'])!=3 or len(pulses)!=3
                or not all(type(v)is int for v in (lower,upper))or not 0<lower<=upper
                or capture.get('device_serial')!=device_serial or not capture.get('source_boot_id')):
            return reject('chirp_pattern_or_provenance_missing')
        result['detected_chirp_count']=3
        direct=_direct_beam_windows(detection,capture,calibration,lower,upper)
        seen=set();all_angles=[];sectors=[];last_source=0;host_bounds=[]
        for index,(pulse,detected,beam)in enumerate(zip(pulses,detection['pulses'],direct),1):
            start,end=detected['start_seconds'],detected['end_seconds'];margin=detection['timing_uncertainty_seconds']
            if (pulse.get('index')!=index or pulse.get('start_seconds')!=start or pulse.get('end_seconds')!=end
                    or not .49<=end-start<=.51 or not 0<margin<.1
                    or index>1 and not .42<=start-detection['pulses'][index-2]['end_seconds']<=.58):
                return reject('chirp_interval_invalid')
            if any(r['robot_id']!=robot_id for key in ('on','off','energy_on','energy_off')for r in beam[key]):
                return reject('chirp_USB_robot_identity_invalid')
            # Qualify each pulse independently. Missing/unlinked observations
            # earn no bearing, but do not erase another pulse's valid evidence.
            if not beam['on'] or not beam['off'] or not beam['energy_on'] or not beam['energy_off']:
                unqualified.append(dict(index=index,reason='chirp_direct_beam_or_ON_OFF_energy_missing'))
                continue
            on_energy=max(r['raw_value']for r in beam['energy_on'])
            off_energy=max(r['raw_value']for r in beam['energy_off'])
            # Same 0.5 quiet/ON amplitude contrast required by recorded PCM;
            # firmware energy is power, so require OFF < ON/4. Activity alone
            # during a chirp cannot establish that beam's source association.
            if on_energy<=0 or off_energy>=on_energy/4:
                unqualified.append(dict(index=index,reason='chirp_beam_energy_not_pulse_linked',
                    beam_energy_ON_peak=on_energy,beam_energy_OFF_peak=off_energy))
                continue
            if len({r['raw_value']for r in beam['on']+beam['off']})==1:
                unqualified.append(dict(index=index,reason='free_beam_held_through_ON_OFF'))
                continue
            angles=[]
            for sample in beam['on']:
                if sample['robot_id']!=robot_id:return reject('chirp_USB_robot_identity_invalid')
                stamp=sample['read_ended_monotonic_ns']
                if stamp in seen:return reject('chirp_USB_sample_repeated')
                earliest=sample['authorization_earliest_monotonic_ns'];latest=sample['authorization_latest_monotonic_ns']
                host_bounds.append((earliest,latest))
                seen.add(stamp);last_source=max(last_source,stamp)
                angle=sample['relative_clockwise_degrees']
                angles.append(angle);sectors.append(('FRONT','RIGHT','REAR','LEFT')[int((angle+45)//90)%4])
            z=sum(complex(math.cos(math.radians(v)),math.sin(math.radians(v)))for v in angles)/len(angles)
            per.append(dict(index=index,reads=len(angles),diagnostic_mean_degrees=math.degrees(math.atan2(z.imag,z.real))%360,
                beam_energy_ON_peak=on_energy,beam_energy_OFF_peak=off_energy,support=beam))
            all_angles+=angles
        if not per:return reject('no_qualified_chirp_direction')
        # Include ALL qualified observations in the same existing consistency
        # tests. Never drop a conflicting qualified pulse or choose a favourite.
        ordered=sorted(set(all_angles));arc=0 if len(ordered)==1 else 360-max((ordered[(i+1)%len(ordered)]-ordered[i])%360 for i in range(len(ordered)))
        z=sum(complex(math.cos(math.radians(v)),math.sin(math.radians(v)))for v in all_angles)/len(all_angles)
        if abs(z)<.9 or arc>60:return reject('contradictory_chirp_sectors')
        region=None
        if len(set(sectors))!=1:
            # Consistent chirp-linked observations can straddle a coarse
            # FRONT boundary. Retain the envelope, never choose/average a sector.
            signed=[(v+180)%360-180 for v in all_angles]
            low,high=min(signed),max(signed)
            labels=set(sectors)
            if labels=={'FRONT','LEFT'} and -90<=low<-45<=high<45:direction='LEFT'
            elif labels=={'FRONT','RIGHT'} and -45<=low<45<=high<=90:direction='RIGHT'
            else:return reject('contradictory_chirp_sectors')
            # Every QUALIFIED chirp passed source/timing/energy checks, and ALL
            # qualified samples fit this tight adjacent-sector envelope. The
            # adjacent LEFT/RIGHT sector sets initial visual-search direction;
            # FRONT samples may cross zero without creating a precise bearing.
            # A pulse may occupy only one member of the pair; it need not straddle the bin.
            region=dict(sectors=['FRONT',direction],turn_direction=direction,
                minimum_clockwise_degrees=low,maximum_clockwise_degrees=high)
        return dict(result,status='COARSE_SEARCH_REGION'if region else'COARSE_SECTOR_HINT',
            sector=None if region else sectors[0],fresh_at_capture=True,
            **({'search_region':region}if region else{}),
            per_chirp=per,qualified_chirp_count=len(per),
            qualified_chirp_indices=[row['index']for row in per],unqualified_chirps=unqualified,
            observation_count=len(all_angles),observed_spread_degrees=arc,
            repeatability_R=abs(z),DSP_source_age_known=False,direction_field='AEC_AZIMUTH_VALUES[2]',
            source_association='matched_chirp_PCM_and_free_beam_ON_OFF_energy',processed_DOA_used=False,
            receiver_robot_id=robot_id,receiver_boot_id=capture['source_boot_id'],device_serial=device_serial,
            last_source_monotonic_ns=last_source,observed_earliest_monotonic_ns=min(v[0]for v in host_bounds),
            observed_latest_monotonic_ns=max(v[1]for v in host_bounds),capture_id=robot_id+':'+capture['WAV_sha256'])
    except (KeyError,TypeError,ValueError,AttributeError,OverflowError):
        return reject('chirp_evidence_invalid')
