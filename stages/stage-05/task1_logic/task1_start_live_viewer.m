function task1_start_live_viewer(sceneDir)
% Launch the installed native ViewerProxy for this 3D experiment only.
% Called by the live model before controller initialization; never runs sim.
persistent viewerProcess
assert(strcmpi(getenv('_CLUSTER_NETWORK_NAME_'),'localhost'), ...
    'Task1:LiveDesktop','Open this model in the dedicated Task 1 PreScan MATLAB desktop (local host alias), not a normal MATLAB session.');
root=getenv('PRESCAN');
exe=fullfile(root,'bin','ViewerProxyFederate.exe');
assert(isfile(exe),'Task1:ViewerProxyMissing','The PreScan ViewerProxy executable is not installed.');
windows=System.Diagnostics.Process.GetProcessesByName('VisViewerApp');
assert(double(windows.Length)>0, ...
    'Task1:ViewerNotOpen','Open this experiment in PreScan and choose File > Show 3D World first.');
if ~isempty(viewerProcess) && ~viewerProcess.HasExited
    return
end
running=System.Diagnostics.Process.GetProcessesByName('ViewerProxyFederate');
assert(double(running.Length)==0,'Task1:ViewerProxyBusy','An unrelated PreScan ViewerProxy is already running. Let its simulation finish first.');
base=fullfile(getenv('PUBLIC'),'Documents','PreScan');
args=sprintf(['--experimentpath "%s" --modelpath "%s" --ulepath "%s" --ulegvpath "%s" ' ...
    '--instancename ViewerProxyFederate_0 --hostname localhost --login tcp://127.0.0.1:9620 --loglevel info'], ...
    sceneDir,fullfile(root,'ModelDepo'),fullfile(base,'UDLibElements'),fullfile(base,'GenericVehicles'));
info=System.Diagnostics.ProcessStartInfo(exe,args);
info.UseShellExecute=false;
info.CreateNoWindow=false;
info.WorkingDirectory=sceneDir;
viewerProcess=System.Diagnostics.Process.Start(info);
fprintf('TASK1_NATIVE_VIEWER_PROXY %d (%s)\n',double(viewerProcess.Id),sceneDir);
end
