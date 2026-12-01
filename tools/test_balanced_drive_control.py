from balanced_drive_control import command,wheel_travel


def test_physical_encoder_mapping():
    left,right=wheel_travel([101000,-201000],[100000,-200000])
    assert left>0 and abs(left-right)<1e-12


def test_correction_slows_leading_wheel():
    v,w=command(.30,.29,.08,.05)
    assert w>0 and v-w*.57/2<v+w*.57/2
    assert command(.29,.30,.08,.05)[1]<0
    assert command(1.,1.,.025,.05)==(0.,0.)


def test_straight_run_with_asymmetric_wheel_response():
    left=right=speed=0.
    errors=[]
    for _ in range(1200):
        speed,w=command(left,right,speed,.05)
        if speed==0 and (left+right)/2>=1.:break
        left+=.94*(speed-w*.57/2)*.05
        right+=(speed+w*.57/2)*.05
        errors.append(abs(left-right))
    assert 1.<=(left+right)/2<1.01
    assert max(errors)<.01


def test_adaptive_breakaway_and_wheel_balance():
    from balanced_drive_control import adaptive_command
    left=right=vl=vr=base=0.
    errors=[]
    for _ in range(1500):
        v,w,base,desired=adaptive_command(left,right,vl,vr,base,.05)
        if (left+right)/2>=1:break
        ul=max(0,min(1000,v*1000-w*285))
        ur=max(0,min(1000,v*1000+w*285))
        # Simulated breakaway threshold + different wheel gain, not a real calibration.
        vl=.94*max(0,(ul-600)*.0004)
        vr=max(0,(ur-600)*.0004)
        left+=vl*.05;right+=vr*.05;errors.append(abs(left-right))
        assert 0<=base<=1000 and max(vl,vr)<.2
    assert 1<=(left+right)/2<1.01
    assert max(errors)<.02
