"""Runtime spawners must select the namespaced YAML and leave motion inactive."""
from pathlib import Path
from types import SimpleNamespace

from match_ur_hardware import operations


def test_runtime_loader_matches_manager_namespace_and_never_activates_motion(tmp_path,monkeypatch):
    arm={'id':'right_front','namespace':'/uwa_hardware/right_front'}
    monkeypatch.setattr(operations,'get_package_share_directory',lambda name:str(tmp_path))
    monkeypatch.setattr(operations,'controller_list',lambda *args:[])
    monkeypatch.setattr(operations,'controller_parameters',lambda *a,**kw:{
        arm['namespace']+'/io_and_status_controller':{'ros__parameters':{'tf_prefix':'right_front_'}}})
    commands=[]
    def run(command,**kwargs):
        commands.append(command)
        file=Path(command[command.index('--param-file')+1])
        assert '/uwa_hardware/right_front/io_and_status_controller' in file.read_text()
        return SimpleNamespace(returncode=0,stdout='ok',stderr='')
    monkeypatch.setattr(operations.subprocess,'run',run)
    operations.load_controllers(object(),arm,mock=False)
    assert len(commands)==2
    for command in commands:
        assert command[-3:]==['--ros-args','-r','__ns:=/uwa_hardware/right_front']
        assert command[command.index('-c')+1]=='/uwa_hardware/right_front/controller_manager'
    assert '--inactive' not in commands[0]
    assert '--inactive' in commands[1]
