function [imageXZ,x,z,meta] = imageBroadsideSARWindow(captureDir, heightY, pixelSize, channel, rangeWindow, azimuthWindow)
%imageBroadsideSARWindow 正侧视条带 SAR：距离匹配滤波 + 相干反投影。
% 在本文件所在目录运行 imageBroadsideSARWindow，即可显示最新完整采集的图像。
% [S,x,z,m] = imageBroadsideSARWindow(captureDir, heightY, pixelSize, channel)
% S 行对应世界 Z，列对应世界 X。heightY 为聚焦平面高度，单位米；
% pixelSize 为像素间距上限（米），默认为 1。返回值保留复数相位。
% 全极化采集可用 channel='all' 返回 HH、HV、VH、VV。
if nargin < 1 || isempty(captureDir)
    root = fullfile(fileparts(mfilename('fullpath')),'..','Data');
    runs = dir(fullfile(root,'SAR_*'));
    runs = runs([runs.isdir] & ~endsWith({runs.name},'~') & ~endsWith({runs.name},'.partial'));
    [~,order] = sort(string({runs.name}),'descend');
    captureDir = '';
    for k = order
        candidate = fullfile(root,runs(k).name);
        if isfile(fullfile(candidate,'metadata.json')) && isfile(fullfile(candidate,'iq.bin'))
            captureDir = candidate;
            break
        end
    end
    assert(~isempty(captureDir),'Data 中没有找到已完成的采集。');
end
if nargin < 2 || isempty(heightY), heightY = 0; end
if nargin < 3 || isempty(pixelSize), pixelSize = 1; end
if nargin < 5 || isempty(rangeWindow), rangeWindow = 'taylor'; end
if nargin < 6 || isempty(azimuthWindow), azimuthWindow = 'hann'; end
validateattributes(heightY,{'numeric'},{'scalar','real','finite'});
validateattributes(pixelSize,{'numeric'},{'scalar','real','finite','positive'});
meta = jsondecode(fileread(fullfile(captureDir,'metadata.json')));
if nargin >= 4 && strcmpi(channel,'all')
    labels = ["HH","HV","VH","VV"];
    assert(isfield(meta,'channels') && all(ismember(labels,string(meta.channels))), ...
        '该次采集未包含四个通道。请使用该次采集的通道，或勾选 Full Polarimetry 重新采集。');
    for j = 1:numel(labels)
        [plane,x,z] = imageBroadsideSARWindow(captureDir,heightY,pixelSize,labels(j));
        if j == 1
            imageXZ = zeros([size(plane),4],'like',plane);
        end
        imageXZ(:,:,j) = plane;
    end
    if nargout == 0
        mag = abs(imageXZ);
        peak = max(mag,[],'all');
        db = 20*log10(max(mag/max(realmin,peak),1e-3));
        figure('Name','全极化正侧视条带 SAR');
        tiledlayout(2,2);
        for j = 1:4
            nexttile; imagesc(x,z,db(:,:,j),[-60 0]); axis xy image;
            xlabel('世界 X (m)'); ylabel('世界 Z (m)'); title(labels(j));
            cb = colorbar; ylabel(cb,'相对四通道共同峰值 (dB)');
        end
        colormap(gray);
    end
    return
end
dyLook = meta.lookY-meta.satelliteY;
dzLook = meta.lookZ-meta.satelliteZ;
rLook = hypot(dyLook,dzLook);
assert(rLook>0 && dzLook~=0 && abs(meta.lookX-meta.initialX)<=1e-10*rLook, ...
    '需要沿 +X 直线飞行、固定波束垂直于航向的正侧视条带数据。');
c = 299792458;
fs = meta.sampleRateHz;
nr = meta.samplesPerPulse;
np = meta.pulses;
% Optional channel: 'HH','HV','VH','VV', transmit letter first.
iqName = 'iq.bin';
if nargin >= 4 && ~isempty(channel)
    channel = upper(string(channel));
    assert(isscalar(channel) && any(channel==["HH","HV","VH","VV"]),'Invalid SAR channel.');
    if isfield(meta,'channels')
        index = find(string(meta.channels)==channel,1);
        assert(~isempty(index),'Requested polarization was not recorded.');
        names = string(meta.channelFiles);
        iqName = names(index);
    else
        assert(isfield(meta,'transmitPolarization') && isfield(meta,'receivePolarization') && ...
            (string(meta.transmitPolarization)+string(meta.receivePolarization))==channel, ...
            'Legacy capture does not identify the requested channel.');
    end
end
iqPath = fullfile(captureDir,iqName);
file = dir(iqPath);
assert(isscalar(file) && file.bytes==16*np*nr,'iq.bin 的长度与元数据不符。');
fid = fopen(iqPath,'rb','ieee-le');
assert(fid>=0,'无法打开 iq.bin。');
cleanup = onCleanup(@() fclose(fid)); %#ok<NASGU>

x = meta.regionX + linspace(-0.5,0.5,ceil(meta.regionWidth/pixelSize)+1)*meta.regionWidth;
z = meta.regionZ + linspace(-0.5,0.5,ceil(meta.regionDepth/pixelSize)+1)'*meta.regionDepth;
dy = heightY-meta.satelliteY;
dz = z-meta.satelliteZ;
crossRange = hypot(dy,dz);
alongBeam = (dy*dyLook + dz*dzLook)/rLook;
acrossBeam = (dy*dzLook - dz*dyLook)/rLook;
halfAz = deg2rad(meta.beamAzimuthDeg/2);
halfEl = deg2rad(meta.beamRangeDeg/2);
% Azimuth window over the beam dwell of the scene centre, not the whole track.
forward = [meta.lookX-meta.initialX, meta.lookY-meta.satelliteY, meta.lookZ-meta.satelliteZ];
forward = forward/norm(forward);
wAz = zeros(1,np);
p0 = np; p1 = -1;
for p = 0:np-1
    sx = meta.initialX + p*meta.speedMetersPerSecond/meta.prfHz;
    d = [meta.regionX-sx, heightY-meta.satelliteY, meta.regionZ-meta.satelliteZ];
    d = d/norm(d);
    azi = atan2(d(1),hypot(d(2),d(3))) - atan2(forward(1),hypot(forward(2),forward(3)));
    total = atan2(norm(cross(d,forward)),dot(d,forward));
    r = sqrt(max(0,total^2-azi^2));
    if d(3)*forward(2)-d(2)*forward(3) < 0, r = -r; end
    if abs(azi)<=halfAz && abs(r)<=halfEl
        p0 = min(p0,p); p1 = max(p1,p);
    end
end
if p1>=p0
    wAz(p0+1:p1+1) = sarWindow(azimuthWindow, p1-p0+1);
end
imageXZ = complex(zeros(numel(z),numel(x)));

% 发射脉冲以双程时延为中心。线性卷积后从 half+1 开始取样，以对齐零延迟。
half = floor(meta.pulseSeconds*fs/2);
t = (-half:half)'/fs;
replica = exp(1i*pi*(meta.bandwidthHz/meta.pulseSeconds)*t.^2);
wR = sarWindow(rangeWindow, numel(t));
replica = replica .* wR(:);
nfft = 2^nextpow2(nr+numel(t)-1);
H = fft(conj(flipud(replica)),nfft)/numel(t);
for first = 1:64:np
    count = min(64,np-first+1);
    raw = fread(fid,[2*nr,count],'double=>double');
    assert(size(raw,2)==count,'I/Q 数据读取不完整。');
    block = complex(raw(1:2:end,:),raw(2:2:end,:));
    profiles = ifft(fft(block,nfft,1).*H,[],1);
    profiles = profiles(half+(1:nr),:);
    for k = find(any(block~=0,1))
        pulse = first+k-2;    % Unity 的脉冲下标从 0 开始
        sx = meta.initialX + pulse*meta.speedMetersPerSecond/meta.prfHz;
        dx = x-sx;
        R = hypot(crossRange,dx);
        az = atan2(dx,crossRange);
        total = atan2(hypot(acrossBeam,dx),alongBeam);
        inBeam = abs(az)<=halfAz & max(0,total.^2-az.^2)<=halfEl^2;
        delay = 2*R/c;
        sample = 1+(delay-meta.firstFastTimeSeconds)*fs;
        use = find(inBeam & sample>=1 & sample<=nr);
        if isempty(use), continue; end
        lo = min(floor(sample(use)),nr-1);
        frac = sample(use)-lo;
        profile = profiles(:,k);
        v = (1-frac).*profile(lo) + frac.*profile(lo+1);
        phase = exp(2i*pi*mod(meta.carrierHz*delay(use),1));
        imageXZ(use) = imageXZ(use) + v.*phase*wAz(pulse+1);
    end
end
if nargout==0
    mag = abs(imageXZ);
    peak = max(mag,[],'all');
    if peak==0, warning('当前聚焦平面没有可用回波。'); end
    db = 20*log10(max(mag/max(peak,realmin),1e-3));
    figure('Name','正侧视条带 SAR');
    imagesc(x,z,db,[-60 0]);
    axis xy image; colormap(gray);
    cb = colorbar; ylabel(cb,'相对峰值 (dB)');
    xlabel('方位向 · 世界 X (m)'); ylabel('地距向 · 世界 Z (m)');
    title(sprintf('正侧视条带 SAR | %s range / %s dwell azimuth',rangeWindow,azimuthWindow));
end
end


function w = sarWindow(name,n)
name = lower(string(name));
switch name
    case "hamming", w = hamming(n);
    case "hann", w = hann(n);
    case "blackman", w = blackman(n);
    case "blackmanharris", w = blackmanharris(n);
    case "kaiser", w = kaiser(n,8);
    case "chebwin", w = chebwin(n,60);
    case "taylor", w = taylorwin(n,4,-40);
    otherwise, w = feval(char(name),n);
end
w = w(:);
end
