function task1_prepare_actors(scenePath)
% Prepare actor data for the road saved in the PreScan Experiment Editor.
% Run in MATLAB desktop with the target experiment closed in PreScan.
% Opens/compiles/runs no external software. Official template is read only.
assert(isfile(scenePath), 'Task1:SceneMissing', 'Save the imported road in PreScan first.');
[folder,name,ext] = fileparts(scenePath);
assert(strcmpi(ext,'.pex') && strcmp(name,'Task1_CoopLaneChange'), 'Task1:WrongScene', 'Unexpected experiment.');
assert(isfile(fullfile(folder,[name '.pepb'])), 'Task1:RoadDataMissing', 'Imported road companion is missing.');
base = xmlread(scenePath);
root = base.getDocumentElement();
assert(strcmp(char(root.getAttribute('id')),name), 'Task1:WrongScene', 'Experiment ID does not match its file.');
roads = root.getElementsByTagName('GraphBasedElementBase');
assert(roads.getLength() == 1, 'Task1:RoadMissing', 'Expected the single imported road.');
actors = one(root,'Actors');
assert(actors.getElementsByTagName('Actor').getLength() == 0, 'Task1:AlreadyPopulated', 'Refusing to overwrite any existing actors.');
repository = getenv('EXPREPOS');
assert(~isempty(repository), 'Task1:NotInitialized', 'Start MATLAB with the PreScan desktop launcher.');
reference = xmlread(fullfile(repository,'DemoExperiments','Demo_CooperativeDriving','Demo_CooperativeDriving.pex'));
refActors = reference.getElementsByTagName('Actor');
template = [];
for k=0:refActors.getLength()-1
    item=refActors.item(k);
    if strcmp(char(item.getAttribute('id')),'BMW_X5_1')
        template=item;
        break
    end
end
assert(~isempty(template), 'Task1:TemplateMissing', 'BMW library instance not found in the official example.');
for k=1:2
    a = base.importNode(template,true);
    names = {'CarA','CarB'}; desc = {'A - target lane','B - lane changing car'};
    a.setAttribute('id',names{k}); a.setAttribute('Description',desc{k});
    a.setAttribute('UniqueId',sprintf('%d',100+k)); a.setAttribute('NumericalID',sprintf('%d',3+k));
    a.setAttribute('DynamicsConfiguration','None');
    a.setAttribute('UserSpecifiedControl','false');
    pos = one(a,'Location'); x0=[0 20]; y0=[5.625 1.875];
    pos.setAttribute('X',sprintf('%.12g',x0(k))); pos.setAttribute('Y',sprintf('%.12g',y0(k)));
    heading = one(a,'Orientation'); heading.setAttribute('Heading','0');
    for prop={'Sensors','Trajectories','Cameras'}
        n=one(a,prop{1}); while n.hasChildNodes(), n.removeChild(n.getFirstChild()); end
    end
    io=one(a,'ObjectSimulatorInfo');
    io.setAttribute('StateActuator','true');
    io.setAttribute('SelfSensor','true');
    io.setAttribute('AlwaysOnCompilationSheet','true');
    acts=io.getElementsByTagName('VisualizationActuator');
    for j=0:acts.getLength()-1, acts.item(j).setAttribute('EnableActuator','false'); end
    actors.appendChild(a);
end
cfg=one(root,'SimulationConfiguration');
assert(strcmp(char(cfg.getAttribute('IntegrationFrequency')),'20'), 'Task1:SampleRate', 'Expected 20 Hz.');
% Use the verified numeric mode for wiring/activation checks. The real 3D
% viewer has a separate acceptance record; do not remove its road data.
cfg.setAttribute('DisableVisualWorld','true');
root.setAttribute('TotalSimulationTime','30');
root.setAttribute('Built','false'); root.setAttribute('Parsed','false');
backup=fullfile(folder,[name '.before-actors.pex.bak']);
assert(~isfile(backup),'Task1:BackupExists','Existing backup requires inspection; no replacement done.');
copyfile(scenePath,backup);
out=fullfile(folder,[name '.prepared.pex']);
xmlwrite(out,base);
check=xmlread(out);
assert(check.getElementsByTagName('Actor').getLength()==2,'Task1:WriteValidation','Actor count not two.');
movefile(out,scenePath,'f');
fprintf('TASK1_ACTORS_PREPARED: CarA CarB, no trajectories. Open and Build in PreScan.\n%s\n',scenePath);
end

function n = one(root,name)
nodes=root.getElementsByTagName(name);
assert(nodes.getLength()>=1,'Task1:MissingNode','Expected node %s',name);
n=nodes.item(0);
end
