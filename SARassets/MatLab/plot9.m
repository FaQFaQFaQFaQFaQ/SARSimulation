% plot9.m
% 9-angle RCS comparison figure for the results document.
load('plate_angles9.mat');
rcsMom = 10*log10(4*pi*abs(Smom).^2);
csharpAbs = csharp + rcsMom(1);   % C# is relative to the 0-deg peak

h = figure('Visible','off','Color','w','Position',[100 100 1100 560]);
plot(angles, rcsMom, 'o-', 'LineWidth', 1.8, 'MarkerSize', 8, 'Color', [0 0.2 0.7]); hold on;
plot(angles, csharpAbs, 's--', 'LineWidth', 1.8, 'MarkerSize', 8, 'Color', [0.85 0.2 0.1]);
grid on; box on;
xlabel('Incidence angle (deg)');
ylabel('RCS (dBsm)');
legend('MoM', 'C# PO+PTD', 'Location', 'southwest');
title('9 plates: MoM vs C# PO+PTD');
xlim([0 75]);
ylim([-20 15]);
saveas(h, 'plate_rcs_9angle.png');
fprintf('saved plate_rcs_9angle.png\n');
