function task1_enable_live3d_button(model)
% Attach the native ViewerProxy bootstrap to the Simulink Run button.
% Only the isolated live 3D experiment is modified.
file=get_param(model,'FileName');
sceneDir=fileparts(file);
assert(contains(strrep(sceneDir,'\','/'),'/Task1_Live3D/'), ...
    'Task1:NotTheLiveCopy','Refusing to change a model outside the live 3D experiment.');
root=xmlread(fullfile(sceneDir,'Task1_CoopLaneChange.pex'));
sc=root.getElementsByTagName('SimulationConfiguration').item(0);
assert(strcmp(char(sc.getAttribute('DisableVisualWorld')),'false') && ...
       strcmp(char(sc.getAttribute('SimulationTimescale')),'1'), ...
    'Task1:VisualizationSettings','The scene must have native visualization and time scale 1.');
codeRoot=fileparts(fileparts(mfilename('fullpath')));
fileName='task1_start_live_viewer.m';
copyfile(fullfile(codeRoot,'task1_logic',fileName),fullfile(sceneDir,'task1_logic',fileName),'f');
addpath(fullfile(sceneDir,'task1_logic'),'-begin');
prev=get_param(model,'InitFcn');
if ~contains(prev,'%TASK1_LIVE3D_PROXY')
    code=sprintf('\n%%TASK1_LIVE3D_PROXY\ntask1_start_live_viewer(fileparts(get_param(bdroot,''FileName'')));');
    set_param(model,'InitFcn',[prev code]);
end
set_param([model '/Controller'],'ControllerOptions','''federate_deploy=0''');
set_param(model,'SimulationMode','normal','StopTime','30');
save_system(model);
fprintf('TASK1_LIVE3D_BUTTON_ENABLED: %s\n',file);
end
