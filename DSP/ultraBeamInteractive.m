function ultraBeamInteractive
% Interactive beamformer with live amplitude-weight plot
%
% Controls:
%   • N      = elements (2–32)
%   • d      = spacing (0.1λ–2λ)
%   • phi0   = steering angle (–90…+90°)
%   • Window = {'Uniform','Hamming','Hann','Blackman','Chebyshev'}

% ---- physical constants ----
f0     = 40e3;            
c      = 343;             
lambda = c/f0;            
k      = 2*pi/lambda;     

% ---- defaults ----
defaults.N      = 8;
defaults.d      = 0.5*lambda;
defaults.phi0   = 0;
defaults.window = 1;  % index into window list

windowList = {'Uniform','Hamming','Hann','Blackman','Chebyshev'};

% ---- figure + axes ----
hFig = figure('Name','Ultrasonic Beamforming','NumberTitle','off', ...
              'Position',[100 100 900 550]);

% Polar beampattern
hAx1 = polaraxes('Parent',hFig, ...
     'Units','normalized','Position',[0.05 0.25 0.55 0.70], ...
     'ThetaZeroLocation','top','ThetaDir','clockwise','RLim',[-40 0]);
grid(hAx1,'on');
title(hAx1,'Array Factor (dB)');

% Amplitude weights bar-plot
hAx2 = axes('Parent',hFig, ...
     'Units','normalized','Position',[0.65 0.50 0.30 0.40]);
barHandle = bar(hAx2,1:defaults.N,ones(defaults.N,1),'FaceColor',[.2 .6 .5]);
xlabel(hAx2,'Element n');
ylabel(hAx2,'Weight a_n');
title(hAx2,'Amplitude Weights');

% ---- UI controls ----
uicontrol('Parent',hFig,'Style','text','Units','normalized', ...
    'Position',[0.65 0.42 0.10 0.04],'String','Window:','HorizontalAlignment','left');
winMenu = uicontrol('Parent',hFig,'Style','popupmenu','Units','normalized', ...
    'Position',[0.75 0.42 0.20 0.05],'String',windowList, ...
    'Value',defaults.window,'Callback',@onControl);

sN = uicontrol('Parent',hFig,'Style','slider','Units','normalized', ...
    'Position',[0.05 0.15 0.55 0.04],'Min',2,'Max',32,'Value',defaults.N, ...
    'SliderStep',[1/30 5/30],'Callback',@onControl);
uicontrol('Parent',hFig,'Style','text','Units','normalized', ...
    'Position',[0.62 0.15 0.03 0.04],'String','N');

sd = uicontrol('Parent',hFig,'Style','slider','Units','normalized', ...
    'Position',[0.05 0.08 0.55 0.04],'Min',0.1*lambda,'Max',2*lambda, ...
    'Value',defaults.d,'Callback',@onControl);
uicontrol('Parent',hFig,'Style','text','Units','normalized', ...
    'Position',[0.62 0.08 0.03 0.04],'String','d');

sPhi = uicontrol('Parent',hFig,'Style','slider','Units','normalized', ...
    'Position',[0.05 0.01 0.55 0.04],'Min',-90,'Max',90, ...
    'Value',defaults.phi0,'Callback',@onControl);
uicontrol('Parent',hFig,'Style','text','Units','normalized', ...
    'Position',[0.62 0.01 0.05 0.04],'String','phi0');

% ---- initial draw ----
updatePlots();

% ---- unified callback ----
    function onControl(~,~)
        updatePlots();
    end

% ---- update both plots ----
    function updatePlots
        % read controls
        N    = round(sN.Value);
        d    = sd.Value;
        phi0 = deg2rad(sPhi.Value);
        wIdx = winMenu.Value;
        wType = windowList{wIdx};

        % build amplitude window
        switch wType
          case 'Uniform'
            a = ones(N,1);
          case 'Hamming'
            a = hamming(N);
          case 'Hann'
            a = hann(N);
          case 'Blackman'
            a = blackman(N);
          case 'Chebyshev'
            a = chebwin(N,30); % 30 dB sidelobe
        end
        a = a./max(a);

        % update bar plot
        barHandle.XData = 1:N;
        barHandle.YData = a;
        xlim(hAx2,[0 N+1]);
        ylim(hAx2,[0 1.1]);

        % compute beampattern
        theta = linspace(-pi/2,pi/2,1801);
        psi0  = -k*d*sin(phi0);
        idx   = (0:N-1).';
        AF    = abs(sum(a .* exp(1j*(idx.*(k*d*sin(theta)+psi0))),1))/N;
        AFdB  = 20*log10(AF./max(AF));

        % update polar plot
        cla(hAx1);
        polarplot(hAx1,theta,AFdB,'LineWidth',1.3);
        drawnow;
    end

end
