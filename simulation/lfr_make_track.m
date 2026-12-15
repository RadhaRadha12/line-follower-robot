function trk = lfr_make_track()
% Rounded-rectangle loop with an S-bend on the top straight (added Dec 2026).
    s = linspace(0, 2*pi, 4000)'; s(end) = [];
    n = 4;  a = 1.10;  b = 0.70;
    x = a * sign(cos(s)).*abs(cos(s)).^(2/n);
    y = b * sign(sin(s)).*abs(sin(s)).^(2/n);
    top = y > 0.5 & abs(x) < 0.6;
    y(top) = y(top) - 0.12*sin(pi*(x(top) + 0.6)/0.6).^1 .* cos(pi*x(top)/1.2).^2;
    % resample evenly
    d = [0; cumsum(hypot(diff(x), diff(y)))];
    L = d(end) + hypot(x(1)-x(end), y(1)-y(end));
    si = (0:0.002:L-0.002)';
    xx = interp1([d; L], [x; x(1)], si);  yy = interp1([d; L], [y; y(1)], si);
    trk.x = xx; trk.y = yy; trk.s = si; trk.L = L;
end
