import csv
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace
import pytest
from flight_modes.trajectory_flight_metrics import FlightTraceWriter


def test_simultaneous_vehicle_and_repeated_session_writes_are_isolated(tmp_path):
    def write(index):
        writer=FlightTraceWriter.for_vehicle(tmp_path,f'Drone{index%2+1}')
        path=Path(writer.path)
        writer.write_row([index]+['sentinel']*15);writer.close()
        return index,path
    with ThreadPoolExecutor(max_workers=4) as executor:outputs=list(executor.map(write,range(24)))
    assert len({path for _,path in outputs})==24
    for index,path in outputs:
        with path.open(newline='',encoding='utf-8') as stream:rows=list(csv.reader(stream))
        assert len(rows)==2 and rows[1][0]==str(index)
        assert rows[0]==FlightTraceWriter._COLUMNS


def test_name_collision_refuses_to_overwrite_previous_trace(tmp_path,monkeypatch):
    monkeypatch.setattr('uuid.uuid4',lambda:SimpleNamespace(hex='same-session'))
    first=FlightTraceWriter.for_vehicle(tmp_path,'Drone1');first.write_row(['preserved']);first.close()
    before=Path(first.path).read_bytes()
    with pytest.raises(FileExistsError):FlightTraceWriter.for_vehicle(tmp_path,'Drone1')
    assert Path(first.path).read_bytes()==before


@pytest.mark.parametrize('name',['../Drone1','a/b\\c','无人机1'])
def test_vehicle_name_cannot_escape_output_directory(tmp_path,name):
    writer=FlightTraceWriter.for_vehicle(tmp_path,name);writer.close()
    assert Path(writer.path).resolve().parent==tmp_path.resolve()
