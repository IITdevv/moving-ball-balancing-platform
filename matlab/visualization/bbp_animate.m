function nframes = bbp_animate(log, p, ttl, path, fps)
%BBP_ANIMATE 3D world view + tray-local top view rendered ONLY from logged states (MPEG-4).
if nargin < 5, fps = 30; end
t = log.t; dt = t(2) - t(1);
targets = (0:1/fps:t(end))';
idx = min(max(round(targets/dt) + 1, 1), numel(t));
assert(max(abs(t(idx) - targets)) <= dt/2 + 1e-12, 'frame/solver timestamp mismatch');
L = p.plate.half_width; r = p.ball.radius; h = p.plate.pivot_height; tr = p.carriage.travel;
[sx, sy, sz] = sphere(16); sx = r*sx; sy = r*sy; sz = r*sz;
f = figure('Visible', 'off', 'Position', [0 0 1280 720], 'Color', 'w');
theme(f, 'light');
vw = VideoWriter(path, 'MPEG-4'); vw.FrameRate = fps; vw.Quality = 90; open(vw);
ax3 = axes(f, 'Position', [0.03 0.25 0.55 0.64]);
axt = axes(f, 'Position', [0.64 0.40 0.32 0.48]);
axs = axes(f, 'Position', [0.06 0.06 0.90 0.12]); hold(axs, 'on');
plot(axs, t, 1e3*log.x, 'Color', [0.12 0.47 0.71]); plot(axs, t, 1e3*log.y, 'Color', [0.84 0.15 0.16]);
plot(axs, t, 1e3*log.Xc/5, 'k--'); xlim(axs, [t(1) t(end)]); ylabel(axs, 'mm');
legend(axs, {'x', 'y', 'X_c/5'}, 'Orientation', 'horizontal', 'Location', 'northeast', 'FontSize', 7, 'AutoUpdate', 'off');
cur = xline(axs, 0, 'k');
for n = 1:numel(idx)
    i = idx(n);
    R = bbp_rotation(log.alpha(i), log.beta(i));
    piv = [log.Xc(i); 0; h];
    cla(ax3); hold(ax3, 'on');
    plot3(ax3, [-tr/2-0.05, tr/2+0.05], [0.03 0.03], [0 0], 'Color', [0.4 0.4 0.4], 'LineWidth', 2);
    plot3(ax3, [-tr/2-0.05, tr/2+0.05], [-0.03 -0.03], [0 0], 'Color', [0.4 0.4 0.4], 'LineWidth', 2);
    Lk = draw_mechanism(ax3, p, log.Xc(i), log.alpha(i), log.beta(i));
    cr = [-1 -1; 1 -1; 1 1; -1 1] * L;
    P = piv + R * [cr'; zeros(1, 4)];
    patch(ax3, P(1,:), P(2,:), P(3,:), [0.81 0.89 0.96], 'EdgeColor', [0.12 0.31 0.47], 'LineWidth', 1.2, 'FaceAlpha', 0.45);
    j0 = max(1, i - round(1.0/dt));
    TR = piv + R * [log.x(j0:i)'; log.y(j0:i)'; 0.001*ones(1, i-j0+1)];
    plot3(ax3, TR(1,:), TR(2,:), TR(3,:), 'Color', [0.89 0.29 0.28], 'LineWidth', 1.2);
    c = piv + R * [log.x(i); log.y(i); r];
    surf(ax3, c(1)+sx, c(2)+sy, c(3)+sz, 'FaceColor', [0.23 0.23 0.23], 'EdgeColor', 'none');
    rw = piv + R * [log.x_ref(i); log.y_ref(i); 0.001];
    plot3(ax3, rw(1), rw(2), rw(3), 'rx', 'MarkerSize', 9, 'LineWidth', 1.5);
    axis(ax3, 'equal'); xlim(ax3, [-tr/2-0.08, tr/2+0.08]); ylim(ax3, [-0.2 0.2]); zlim(ax3, [0 0.3]);
    view(ax3, 30, 22)   % = matplotlib azim -60 (MATLAB azimuth is measured from -Y); camlight(ax3, 'headlight'); lighting(ax3, 'gouraud'); grid(ax3, 'on');
    xlabel(ax3, 'world X [m]'); ylabel(ax3, 'world Y [m]'); zlabel(ax3, 'Z [m]');
    title(ax3, sprintf('World view   t = %.3f s (logged)', t(i)));
    cla(axt); hold(axt, 'on');
    rectangle(axt, 'Position', 1e3*[-L -L 2*L 2*L], 'FaceColor', [0.93 0.96 0.98], 'EdgeColor', [0.12 0.31 0.47], 'LineWidth', 1.5);
    rectangle(axt, 'Position', 1e3*[-p.rim -p.rim 2*p.rim 2*p.rim], 'EdgeColor', 'k', 'LineStyle', ':');
    j0 = max(1, i - round(1.0/dt));
    plot(axt, 1e3*log.x(j0:i), 1e3*log.y(j0:i), 'Color', [0.5 0.5 0.5]);
    rectangle(axt, 'Position', 1e3*[log.x(i)-r, log.y(i)-r, 2*r, 2*r], 'Curvature', [1 1], 'FaceColor', [0.69 0.69 0.69]);
    plot(axt, 1e3*log.x_ref(i), 1e3*log.y_ref(i), 'rx', 'MarkerSize', 9, 'LineWidth', 1.5);
    axis(axt, 'equal'); xlim(axt, 1e3*[-L L] + [-5 5]); ylim(axt, 1e3*[-L L] + [-5 5]);
    xlabel(axt, 'tray x [mm]'); ylabel(axt, 'tray y [mm]'); title(axt, 'Tray-local top view');
    text(axt, -1e3*L, -1e3*L - 30, sprintf(['\\alpha = %+6.2f deg   \\beta = %+6.2f deg\n' ...
        'servo horns %+5.1f / %+5.1f deg\n' ...
        'X_c = %+.3f m   V_c = %+.3f m/s   a_c = %+.2f m/s^2'], rad2deg(log.alpha(i)), rad2deg(log.beta(i)), ...
        rad2deg(Lk.theta_x), rad2deg(Lk.theta_y), log.Xc(i), log.Vc(i), log.ac(i)), 'FontName', 'Monospaced', 'FontSize', 9, 'VerticalAlignment', 'top');
    cur.Value = t(i);
    sgtitle(f, {ttl, ['Blue = tilt servos (motors), orange = horns, dark = push-rods; ' ...
        'grey centre post = passive universal joint']}, 'FontSize', 10, 'Interpreter', 'none');
    writeVideo(vw, getframe(f));
end
close(vw); close(f);
nframes = numel(idx);
end

function Lk = draw_mechanism(ax, p, Xc, al, be)
% Carriage deck, passive centre U-joint post and the two servo push-rod linkages (see bbp_linkage).
Lk = bbp_linkage(p, Xc, al, be);
deck = 0.03;
draw_box(ax, [Xc, 0, 0.015], [0.11 0.07 0.015], [0.73 0.73 0.73]);
plot3(ax, [Xc Xc], [0 0], [deck, Lk.pivot(3) - 0.008], 'Color', [0.55 0.55 0.55], 'LineWidth', 2.5);
plot3(ax, Lk.pivot(1), Lk.pivot(2), Lk.pivot(3), 'k.', 'MarkerSize', 16);
S = {Lk.shaft_x, Lk.tip_x, Lk.attach_x, 1; Lk.shaft_y, Lk.tip_y, Lk.attach_y, 2};
for k = 1:2
    sh = S{k,1}; tp = S{k,2}; at = S{k,3};
    half = [0.012 0.012 (sh(3) - deck)/2]; half(S{k,4}) = 0.02;
    draw_box(ax, [sh(1), sh(2), deck + half(3)], half, [0.12 0.23 0.45]);
    plot3(ax, [sh(1) tp(1)], [sh(2) tp(2)], [sh(3) tp(3)], 'Color', [0.92 0.41 0.20], 'LineWidth', 4);
    plot3(ax, [tp(1) at(1)], [tp(2) at(2)], [tp(3) at(3)], 'Color', [0.23 0.23 0.23], 'LineWidth', 2);
end
end

function draw_box(ax, c, s, col)
[X, Y, Z] = ndgrid([-1 1], [-1 1], [-1 1]);
V = [X(:)*s(1)+c(1), Y(:)*s(2)+c(2), Z(:)*s(3)+c(3)];
F = [1 2 4 3; 5 6 8 7; 1 2 6 5; 3 4 8 7; 1 3 7 5; 2 4 8 6];
if nargin < 4, col = [0.55 0.55 0.55]; end
patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', col, 'EdgeColor', 'k', 'FaceAlpha', 0.9);
end
