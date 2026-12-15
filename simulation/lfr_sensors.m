function val = lfr_sensors(pose, trkx, trky, rb)
% 8-sensor IR bar: analogRead()-style values, the line reads LOW (added Dec 2026).
% pose = [x y theta]. Shared by lfr_sim.m and the Simulink model.
    x = pose(1); y = pose(2); th = pose(3);
    sxw = x + rb.sx*cos(th) - rb.sy*sin(th);
    syw = y + rb.sx*sin(th) + rb.sy*cos(th);
    val = zeros(1, 8);
    for i = 1:8
        dmin = min(hypot(trkx - sxw(i), trky - syw(i)));
        cover = min(1, max(0, (rb.halfW + 0.003 - dmin)/0.006));   % partial cover at the tape edge
        val(i) = rb.ir_white - (rb.ir_white - rb.ir_black)*cover + rb.ir_noise*randn;
    end
end
