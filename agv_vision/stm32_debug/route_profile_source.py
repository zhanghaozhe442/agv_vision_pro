"""按区域写回源码；区2不会改区1的具名实测坐标。"""
from pathlib import Path
import re
import shutil
import time


def profile_initializer(config):
    def f(v):
        text=format(float(v),'.9g')
        return text+('f' if '.' in text or 'e' in text else '.0f')
    def row(p):
        return '{{%s},{NAV_%s,%dU}}'%(','.join(f(v) for v in p['target']), 'XY' if p['order']==0 else 'YX',p['ready']&1)
    lines=['volatile AgvRouteProfile nav_start_area2 = {','    {']
    for i,p in enumerate(config['points']):
        lines.append('        '+row(p)+(',' if i<12 else '')+' /* %d %s */'%(i+1,p['name']))
    lines+=['    },','    {'+', '.join(row(p) for p in config['departures'])+'},','    {']
    for i,b in enumerate(config['rectangles']):
        lines.append('        {'+','.join(f(v) for v in b['bounds'])+',%dU}'%b['ready']+(',' if i<4 else ''))
    names=['field_body_length_mm','field_body_width_mm','field_margin_mm','field_edge_margin_mm',
           'field_lookahead_s','field_reverse_x','field_reverse_y','field_edge_tolerance_mm']
    lines+=['    },','    {'+','.join(f(config['settings'][n]) for n in names)+'},',
            '    {'+','.join(str(int(v))+'U' for v in config.get('profile_flags',[0,1,1]))+'}','};']
    return '\n'.join(lines)


def write_profile_source(config, filename, area1_writer):
    path=Path(filename)
    profiles=path.with_name('agv_route_profiles.c')
    area=int(config.get('start_area',1))
    if not profiles.exists():
        if area!=1:
            raise ValueError('源码缺少启停区2模块，停止写入')
        return area1_writer(config,path)
    text=profiles.read_text(encoding='utf-8')
    text,count=re.subn(r'volatile uint8_t nav_start_area_boot\s*=\s*[^;]+;',
                      'volatile uint8_t nav_start_area_boot = %dU;'%area,text,count=1)
    if count!=1:
        raise ValueError('启停区上电选择定义不符')
    if area==2:
        text,count=re.subn(r'volatile AgvRouteProfile nav_start_area2\s*=\s*\{.*?\};',
                          lambda _:profile_initializer(config),text,count=1,flags=re.S)
        if count!=1:
            raise ValueError('启停区2源码表结构不符')
    backup=profiles.with_name(profiles.name+'.before-area-%d.bak'%time.time_ns())
    shutil.copy2(profiles,backup)
    if area==1:
        backup=area1_writer(config,path)
    temp=profiles.with_suffix('.tmp')
    temp.write_bytes(text.replace('\r\n','\n').replace('\n','\r\n').encode('utf-8'))
    temp.replace(profiles)
    return backup
