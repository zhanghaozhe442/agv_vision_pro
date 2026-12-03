"""实际固件控制代码的本地进程；不打开串口、不连接真实电机。"""
import json
import queue
import subprocess
import threading
from .build_engine import build
from route_frame import current_route


class Engine:
    def __init__(self):
        self.process = subprocess.Popen([str(build())],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        self.replies=queue.Queue()
        self.reader=threading.Thread(target=self.read_lines,daemon=True)
        self.reader.start()
        self.metadata={item['id']:item for item in self.request('META')}
        self.byname={item['name']:ident for ident,item in self.metadata.items()}
        self.data={};self.pending_diagnostics=[]
        self.refresh()
        self.lib=self

    def read_lines(self):
        try:
            for line in self.process.stdout:self.replies.put(line)
        finally:self.replies.put(None)

    def request(self,command):
        self.process.stdin.write((command+'\n').encode('ascii'));self.process.stdin.flush()
        try:line=self.replies.get(timeout=3)
        except queue.Empty:raise RuntimeError('仿真控制程序未响应，已停止等待')
        if line is None:raise RuntimeError('仿真控制程序已经退出')
        return json.loads(line)

    def update(self,data):
        self.data=data
        self.pending_diagnostics.extend(data['diagnostics'])
        self.pending_diagnostics=self.pending_diagnostics[-500:]

    def refresh(self):self.update(self.request('STATE'))
    def get(self,name):return self.data['values'][self.indices[self.byname[name]]]

    @property
    def indices(self):
        if not hasattr(self,'_indices'):self._indices={ident:i for i,ident in enumerate(self.metadata)}
        return self._indices

    def set(self,name,value):
        if not self.request('SET %d %.12g'%(self.byname[name],value))['ok']:
            raise ValueError('参数只读或超出范围：'+name)
        self.data['values'][self.indices[self.byname[name]]]=value

    def values(self):return {name:self.get(name) for name in self.byname}
    def tick(self,seconds=.05):self.update(self.request('STEP %d'%max(1,round(seconds/.005))))
    def apply_route(self,config):
        """通过真实固件编辑入口应用预置，只作用于此仿真进程。"""
        config=current_route(config)
        departures=config.get('departures',[dict(target=[-90,1050,180],order=1,ready=0) for _ in range(2)])
        for row,point in list(enumerate(config['points'],1))+list(enumerate(departures,14)):
            for name,value in [('nav_edit_point',row),('nav_edit_kind',0),('nav_edit_order',point['order']),
                ('nav_edit_x',point['target'][0]),('nav_edit_y',point['target'][1]),('nav_edit_yaw',point['target'][2]),
                ('nav_edit_cmd',2),('nav_edit_ready',point['ready']&1),('nav_edit_cmd',5)]:
                self.set(name,value);self.tick(.005)
        for row,rect in enumerate(config['rectangles'],1):
            for name,value in [('field_edit_index',row),('field_edit_ready',rect['ready'])]+list(zip(
                ['field_edit_x_min','field_edit_x_max','field_edit_y_min','field_edit_y_max'],rect['bounds']))+[('field_edit_cmd',2)]:
                self.set(name,value);self.tick(.005)

    def wire(self,data):
        for start in range(0,len(data),100):self.request('WIRE '+data[start:start+100].hex())

    def sim_fault(self,which,value):self.request('FAULT %d %d'%(which,value))
    def sim_frame(self,code,x,y,slot,yaw=0):self.request('FRAME %d %d %d %d %.9g'%(code,x,y,slot,yaw))
    def sim_pose(self,x,y,yaw):self.update(self.request('POSE %.9g %.9g %.9g'%(x,y,yaw)))
    def sim_physical(self,index):return self.data['pose'][index]
    def sim_wheel(self,index):return self.data['wheels'][index]
    def sim_count(self,index):return self.data['counts'][index]
    def sim_route(self,index,field):return self.data['routes'][index][field]
    def sim_rect(self,index,field):return self.data['rects'][index][field]

    def diagnostic_lines(self):
        result,self.pending_diagnostics=self.pending_diagnostics,[]
        return result

    def snapshot_lines(self):
        result=['BEGIN N 4 1 13 5 %d'%self.get('nav_start_area')]
        for row,p in enumerate(self.data['routes']):
            result.append('NP %d %s'%(row+1,' '.join(format(v,'.9g') for v in p)))
        for row,p in enumerate(self.data['rects']):
            result.append('NF %d %s'%(row+1,' '.join(format(v,'.9g') for v in p)))
        for row,p in enumerate(self.data['departures']):
            result.append('ND %d %s'%(row+1,' '.join(format(v,'.9g') for v in p)))
        names=['field_body_length_mm','field_body_width_mm','field_margin_mm','field_edge_margin_mm',
               'field_lookahead_s','field_reverse_x','field_reverse_y','field_edge_tolerance_mm',
               'field_axes_confirmed','field_guard_enabled','field_fault','field_hit','nav_fault','route_config_estimated','field_warn_only']
        result.append('NS '+' '.join(format(self.get(n),'.9g') for n in names))
        result.append('OK N 1')
        return result

    def close(self):
        if self.process.poll() is None:
            self.process.stdin.write(b'QUIT\n');self.process.stdin.flush()
            try:self.process.wait(timeout=1)
            except subprocess.TimeoutExpired:self.process.terminate();self.process.wait(timeout=1)
        for stream in (self.process.stdin,self.process.stdout,self.process.stderr):
            if stream:stream.close()
