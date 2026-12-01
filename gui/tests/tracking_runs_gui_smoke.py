"""C++ recorded runs -> real SerialWorker/FakeSerial -> Qt plots and CSV."""
from pathlib import Path
import csv
import json
import sys
import tempfile
import time
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from PySide6.QtWidgets import QApplication
from app.main_window import MainWindow
from app.serial_worker import SerialWorker
from test_worker import FakeSerial
from test_manual_control import status
from test_tracking_runs import TrackingRunTests

TrackingRunTests.setUpClass()
app=QApplication([]); w=MainWindow(); w.timer.stop(); w.show()
port=FakeSerial(); seen=0; failures=[]
sys.excepthook=lambda *args: (failures.append(args),sys.__excepthook__(*args))
def pump(predicate, timeout=20):
    global seen
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        app.processEvents()
        while seen<len(port.writes):
            request=json.loads(port.writes[seen]); seen+=1
            if request['T']==232:
                stream=TrackingRunTests.streams[(request.get('run',1),request.get('record_type','detailed'))]
                response=stream[request['seq'] or max(stream)]
            else:
                assert request=={'T':211},request
                response=status('ARMED','HOME','COMPLETED')
            port.feed((json.dumps(response)+'\n').encode())
        assert not failures,failures
        if predicate(): return
        w.tracking.capture.next_due=0; w.send_not_before=0; w.tick()
        time.sleep(.002)
    raise AssertionError((w.tracking.capture.message,w.control.phase,port.writes[-3:]))
try:
    pump(lambda:w.scanner is None)
    w.connection.port.addItem('Fake','fake'); w.connection.port.setCurrentIndex(w.connection.port.count()-1)
    with patch('app.main_window.SerialWorker',side_effect=lambda p,b,t:SerialWorker(p,b,t,serial_factory=lambda **kw:port)):
        w.connect_port()
    pump(lambda:w.connected)
    w.feedback_tabs.setCurrentWidget(w.tracking_scroll)
    # Even a request already accepted in the UI must not bulk-read while moving.
    w.control.status=status('HOMING','HOME','RUNNING')
    w.tracking.record_select.setCurrentIndex(2); w.tracking.run_input.setText('1')
    w.tracking.download.click(); count=len(port.writes)
    for _ in range(10): w.tick(); app.processEvents()
    assert len(port.writes)==count
    assert '종료 후' in w.tracking.pause.text()
    w.control.status=status('ARMED','HOME','COMPLETED')
    pump(lambda:w.tracking.capture.download_status=='COMPLETE')
    assert len(w.tracking.capture.rows('detailed'))==128
    assert len(w.tracking.capture.rows('long_term'))>160
    assert 'COMPLETED' in w.tracking.summary.text()
    app.processEvents(); img=w.tracking.plots[0].grab().toImage()
    colors={'#5ce0ae','#c497ef','#6cb4ff','#f6c85f'}
    pixels=sum(img.pixelColor(x,y).name() in colors for x in range(65,img.width()-20) for y in range(65,img.height()-40))
    assert pixels>20,pixels
    for index,kind in ((0,'detailed'),(1,'long_term'),(2,'merged')):
        w.tracking.record_select.setCurrentIndex(index)
        assert len(w.tracking.plots[0].rows)==len(w.tracking.capture.rows(kind))
    w.tracking.run_input.setText('3'); w.tracking.download.click()
    pump(lambda:w.tracking.capture.download_status=='COMPLETE')
    assert 'FAILED' in w.tracking.summary.text()
    assert w.tracking.capture.archives
    with tempfile.TemporaryDirectory() as d:
        path=str(Path(d)/'runs.csv')
        with patch('app.widgets.tracking_panel.QFileDialog.getSaveFileName',return_value=(path,'CSV')):
            w.tracking.save_csv()
        pump(lambda:w.tracking.writer is None)
        with open(path,encoding='utf-8-sig') as stream: rows=list(csv.DictReader(stream))
        assert {r['run'] for r in rows}=={'1','3'}
        assert {r['record_type'] for r in rows}=={'detailed','long_term'}
        assert {r['capture_status'] for r in rows}=={'COMPLETED','FAILED'}
    n=len(w.tracking.capture.export_rows())
    w.disconnect_port(); pump(lambda:w.worker is None)
    assert len(w.tracking.capture.export_rows())==n
    assert all(json.loads(wire)['T'] in (211,232) for wire in port.writes)
    print('PASS: C++ runs -> Fake Serial -> Qt merged traces, no bulk while moving, CSV, disconnect preservation')
finally:
    w.close(); app.processEvents()
