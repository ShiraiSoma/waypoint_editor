#!/usr/bin/env python3
"""ROS不要のオフライン waypoint エディタ。

地図 (map_server 形式の yaml + pgm) の上に waypoint_server 形式の
waypoints / route を表示し、ブラウザ上で手作業で配置・修正して保存する。

  python3 waypoint_editor.py            # 既定のファイルで起動し、ブラウザを開く（README.md 参照）
  python3 waypoint_editor.py --help     # ファイル指定など

- waypoint ファイル先頭の scale / position / euler_angles による座標変換は
  waypoint_server (map.cpp の geometricConverter) と同じ式で適用し、
  エディタ上では地図座標で扱う。保存時は逆変換してファイル座標に戻す。
- 保存のたびに保存先の既存ファイルを config/backup/<日時>/ に退避する。
- 編集中は 20 秒ごとに config/backup/autosave/ へ自動保存し、次回起動時に復元できる。
"""
import argparse
import datetime
import io
import json
import math
import os
import re
import shutil
import subprocess
import sys
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import yaml
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
# 既定ではこのリポジトリを catkin ワークスペースの src/ 直下に置く想定（src/waypoint_editor）。
# 下のパスは main() でコマンドライン引数から決まる。
SRC = os.path.dirname(HERE)   # --ws-src
CFG = None                    # --config-dir（waypoint_server/config）
AUTOSAVE_DIR = None           # <CFG>/backup/autosave

# 開く地図・waypoint・reconfigure は、実際に起動する launch / 設定ファイルから読む（引数で上書き可）
#   地図           : <nav-launch> の arg map_file（map_server と同じく .yaml を付ける）
#   waypoint/route : <wp-launch> の arg config_file（waypoint_server.yaml）の waypoints_file / route_file
#   reconfigure    : <wp-launch> の arg reconfig_file
DEFAULT_NAV_LAUNCH = ('orne_box_navigation_executor', 'launch/play_waypoints_nav_box.launch')
DEFAULT_WP_LAUNCH = ('waypoint_server', 'launch/waypoint_server_options.launch')


class LaunchResolver:
    """roslaunch の $(find pkg) / $(arg name) / $(eval expr) を、ROS なしで解決する（ワークスペースの src 内だけ探す）"""

    def __init__(self, ws_src):
        self.ws_src = ws_src
        self._pkgs = None

    def find(self, name):
        if self._pkgs is None:
            import xml.etree.ElementTree as ET
            self._pkgs = {}
            for root, dirs, files in os.walk(self.ws_src, followlinks=True):
                dirs[:] = [d for d in dirs if not d.startswith('.') and d not in ('build', 'devel', 'install')]
                if 'package.xml' in files:
                    try:
                        n = ET.parse(os.path.join(root, 'package.xml')).getroot().findtext('name')
                        if n:
                            self._pkgs.setdefault(n.strip(), root)
                    except Exception:
                        pass
        if name not in self._pkgs:
            raise ValueError('パッケージ %s が %s に見つかりません' % (name, self.ws_src))
        return self._pkgs[name]

    def subst(self, s, args):
        def to_py(v):
            return {'true': True, 'false': False}.get(str(v).lower(), v)

        def eval_expr(expr):
            env = {'find': self.find, 'arg': lambda n: to_py(args[n]), 'True': True, 'False': False}
            return str(eval(expr, {'__builtins__': {}}, env))

        s = s.strip()
        if s.startswith('$(eval ') and s.endswith(')'):
            return eval_expr(s[len('$(eval '):-1])
        s = re.sub(r'\$\(find ([^)\s]+)\)', lambda m: self.find(m.group(1)), s)
        s = re.sub(r'\$\(arg ([^)\s]+)\)', lambda m: str(args[m.group(1)]), s)
        return s

    def launch_args(self, path, overrides=None):
        """launch ファイル直下の <arg> を上から順に解決して dict で返す"""
        import xml.etree.ElementTree as ET
        args = {}
        for a in ET.parse(path).getroot().findall('arg'):
            name = a.get('name')
            if overrides and name in overrides:
                args[name] = overrides[name]
            elif a.get('value') is not None:
                args[name] = self.subst(a.get('value'), args)
            elif a.get('default') is not None:
                args[name] = self.subst(a.get('default'), args)
        return args


def resolve_from_launch(ws_src, nav_launch, wp_launch):
    """launch / 設定ファイルから、地図・waypoint・route・reconfigure のパスを求める。dict と出どころの説明を返す"""
    r = LaunchResolver(ws_src)
    out, src = {}, {}
    nav = nav_launch or os.path.join(r.find(DEFAULT_NAV_LAUNCH[0]), DEFAULT_NAV_LAUNCH[1])
    a = r.launch_args(nav)
    if 'map_file' in a:
        out['map'] = a['map_file'] + '.yaml'
        src['map'] = '%s の arg map_file' % os.path.basename(nav)
    wpl = wp_launch or os.path.join(r.find(DEFAULT_WP_LAUNCH[0]), DEFAULT_WP_LAUNCH[1])
    a = r.launch_args(wpl)
    if 'config_file' in a:
        with open(a['config_file']) as f:
            cfg = yaml.safe_load(f) or {}
        for key, k in (('waypoints_file', 'waypoints'), ('route_file', 'route')):
            if cfg.get(key):
                out[k] = r.subst(str(cfg[key]), {})
                src[k] = '%s の %s' % (os.path.basename(a['config_file']), key)
        out['config_dir'] = os.path.dirname(a['config_file'])
    if a.get('reconfig_file'):
        out['reconfig'] = a['reconfig_file']
        src['reconfig'] = '%s の arg reconfig_file' % os.path.basename(wpl)
    return out, src


def write_durable(path, text):
    """一時ファイルに書いて fsync してから置き換える（電源断でも中途半端なファイルを残さない）"""
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        f.write(text)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)
    dfd = os.open(os.path.dirname(path) or '.', os.O_RDONLY)
    try:
        os.fsync(dfd)
    finally:
        os.close(dfd)


def norm_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def prop_to_str(v):
    if isinstance(v, bool):
        return 'true' if v else 'false'
    return str(v)


def fmt_num(v):
    v = float(v)
    if v == int(v) and abs(v) < 1e9:
        return str(int(v))
    return '%.7g' % v


def fmt_scalar(s):
    s = str(s)
    if s in ('true', 'false') or re.fullmatch(r'-?\d+(\.\d+)?([eE][-+]?\d+)?', s):
        return s
    if re.fullmatch(r'[A-Za-z_][A-Za-z0-9_\-]*', s):
        return s
    return json.dumps(s, ensure_ascii=False)


class Store:
    def __init__(self, args):
        self.args = args
        self.load_map()
        self.load_reconfig()
        self.load_map_changer()

    # ---------- map ----------
    def load_map(self):
        with open(self.args.map) as f:
            m = yaml.safe_load(f)
        img_path = m['image']
        if not os.path.isabs(img_path):
            img_path = os.path.join(os.path.dirname(self.args.map), img_path)
        img = Image.open(img_path).convert('L')
        buf = io.BytesIO()
        img.save(buf, format='PNG')
        self.map_png = buf.getvalue()
        self.map_meta = dict(
            file=self.args.map, res=float(m['resolution']),
            ox=float(m['origin'][0]), oy=float(m['origin'][1]),
            w=img.width, h=img.height,
        )

    def load_reconfig(self):
        self.reconfig_areas = []
        self.protected_order = None
        spec = self.args.reconfig
        if not spec:
            return
        try:
            if spec.startswith('git:'):
                ref_path = spec[4:]
                text = subprocess.run(['git', '-C', self.args.reconfig_repo, 'show', ref_path],
                                      check=True, capture_output=True, text=True).stdout
            else:
                with open(spec) as f:
                    text = f.read()
        except Exception as e:
            print('warning: reconfig を読めませんでした (%s): %s' % (spec, e))
            return
        d = yaml.safe_load(text) or {}
        self.reconfig_areas = (d.get('waypoint_reconfigure_config') or {}).get('areas') or []

    def load_map_changer(self):
        """map_changer/config/*.yaml の切替 waypoint id（その点を通過した時に地図を切り替える）"""
        self.map_changer_ids = {}
        import glob
        if not self.args.map_changer_dir:
            return
        for f in sorted(glob.glob(os.path.join(self.args.map_changer_dir, '*.yaml'))):
            try:
                with open(f) as fp:
                    d = yaml.safe_load(fp) or {}
            except Exception as e:
                print('warning: map_changer config %s: %s' % (f, e))
                continue
            for c in d.get('config') or []:
                if isinstance(c, dict) and c.get('waypoint_id'):
                    self.map_changer_ids.setdefault(c['waypoint_id'], []).append(
                        'map_changer(%s)' % os.path.basename(f))

    def protected_ids(self, route):
        """id -> 理由のリスト。queue_wait 区間は waypoint_to_posestamped_node と同じく
        route 上の (start-2) 〜 end を、その他の区間は start/end を保護する。"""
        prot = {}
        self.zones = []   # queue_wait 区間: 中に点を挿入すると区間の中身が変わる
        idx = {k: i for i, k in enumerate(route)}
        for a in self.reconfig_areas:
            name, s, e = a.get('name', '?'), a.get('start_id'), a.get('end_id')
            if a.get('queue_wait') and s in idx and e in idx and idx[s] <= idx[e]:
                self.zones.append(dict(name=name, ids=route[max(0, idx[s] - 2):idx[e] + 1]))
                for i in range(max(0, idx[s] - 2), idx[e] + 1):
                    tag = 'start' if i == idx[s] else 'end' if i == idx[e] else 'queue区間'
                    prot.setdefault(route[i], []).append('%s(%s)' % (name, tag))
            else:
                for k, tag in ((s, 'start'), (e, 'end')):
                    if k:
                        prot.setdefault(k, []).append('%s(%s)' % (name, tag))
        for k, tags in getattr(self, 'map_changer_ids', {}).items():
            if k in idx:
                prot.setdefault(k, []).extend(tags)
        return prot

    # ---------- waypoints ----------
    def read_header(self, d):
        h = dict(
            scale=float(d.get('scale', 1.0)),
            position={k: float((d.get('position') or {}).get(k, 0)) for k in 'xyz'},
            euler_angles={k: float((d.get('euler_angles') or {}).get(k, 0)) for k in 'xyz'},
        )
        e = h['euler_angles']
        if abs(e['x']) > 1e-6 or abs(e['y']) > 1e-6:
            sys.exit('header euler_angles x/y が 0 でないファイルには未対応です')
        return h

    def to_map(self, h, x, y, z, yaw):
        p, s, t = h['position'], h['scale'], h['euler_angles']['z']
        px, py, pz = x + p['x'], y + p['y'], z + p['z']
        c, sn = math.cos(t), math.sin(t)
        return s * (c * px - sn * py), s * (sn * px + c * py), s * pz, norm_angle(yaw + t)

    def to_file(self, h, mx, my, mz, myaw):
        p, s, t = h['position'], h['scale'], h['euler_angles']['z']
        x, y, z = mx / s, my / s, mz / s
        c, sn = math.cos(-t), math.sin(-t)
        return c * x - sn * y - p['x'], sn * x + c * y - p['y'], z - p['z'], norm_angle(myaw - t)

    def load_data(self):
        with open(self.args.waypoints) as f:
            d = yaml.safe_load(f)['waypoint_server']
        self.header = self.read_header(d)
        wps = []
        for w in d.get('waypoints') or []:
            pos, e = w['position'], w.get('euler_angles') or {}
            if abs(float(e.get('x', 0))) > 1e-6 or abs(float(e.get('y', 0))) > 1e-6:
                print('warning: %s の euler x/y が 0 でない（yaw のみ編集されます）' % w['id'])
            mx, my, mz, myaw = self.to_map(self.header, float(pos['x']), float(pos['y']),
                                           float(pos.get('z', 0)), float(e.get('z', 0)))
            wps.append(dict(
                id=w['id'], x=mx, y=my, z=mz, yaw=myaw,
                ex=float(e.get('x', 0)), ey=float(e.get('y', 0)),
                props=[dict(key=str(p['key']), value=prop_to_str(p['value'])) for p in (w.get('properties') or [])],
            ))
        with open(self.args.route) as f:
            r = yaml.safe_load(f)['waypoint_server']['route']
        route = list(r.get('ids') or [])
        known = {w['id'] for w in wps}
        missing = [k for k in route if k not in known]
        warnings = []
        if missing:
            route = [k for k in route if k in known]
            warnings.append('route にあるが waypoint ファイルに無い id を %d 件外しました: %s' % (len(missing), ', '.join(missing)))
            print('warning:', warnings[-1])
        self.reconfig_ids = self.protected_ids(route)
        # 保存時チェック用: 保護点の route 上の並び（route に入っているものだけ）
        self.protected_order = [k for k in route if k in self.reconfig_ids]
        return dict(
            map=self.map_meta, waypoints=wps,
            route=route, skip=int(r.get('count_of_skip_ids', 0)),
            reconfig=self.reconfig_ids, zones=self.zones, warnings=warnings,
            files=dict(reconfig=self.args.reconfig, waypoints_in=self.args.waypoints, route_in=self.args.route,
                       waypoints_out=self.args.out_waypoints, route_out=self.args.out_route),
        )

    # ---------- save ----------
    def save(self, data):
        wps, route, skip = data['waypoints'], data['route'], int(data.get('skip', 0))
        ids = [w['id'] for w in wps]
        if len(ids) != len(set(ids)):
            raise ValueError('waypoint id が重複しています')
        missing = [i for i in route if i not in set(ids)]
        if missing:
            raise ValueError('route に存在しない id があります: %s' % missing[:3])
        if len(route) != len(set(route)):
            raise ValueError('route に同じ id が複数回入っています')
        if self.protected_order:
            ps = set(self.protected_order)
            now = [k for k in route if k in ps]
            if now != self.protected_order:
                lost = [k for k in self.protected_order if k not in set(route)]
                raise ValueError('保護点（reconfigure / map_changer）が%s。保存を中止しました' %
                                 ('route から %d 点消えています' % len(lost) if lost else '並び替えられています'))
        idx = {k: i for i, k in enumerate(route)}
        for z in getattr(self, 'zones', []):
            ids = [k for k in z['ids'] if k in idx]
            if ids and route[idx[ids[0]]:idx[ids[-1]] + 1] != z['ids']:
                raise ValueError('%s の区間（start の2つ手前〜end）に点が追加・削除されています。保存を中止しました' % z['name'])

        wtext, rtext = self.render(wps, route, skip)

        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        bdir = os.path.join(CFG, 'backup', stamp)
        backups = []
        for path, text in ((self.args.out_waypoints, wtext), (self.args.out_route, rtext)):
            if os.path.exists(path):
                os.makedirs(bdir, exist_ok=True)
                dst = os.path.join(bdir, os.path.basename(os.path.dirname(path)) + '_' + os.path.basename(path))
                if not os.path.exists(dst):  # 同じ秒に複数回保存しても最初の状態を残す
                    shutil.copy2(path, dst)
                    backups.append(dst)
            write_durable(path, text)
        self.mark_autosave_saved()
        # 以降の「再読込」は保存したファイルを読む（入力と保存先が別だと古い組を読み直してしまうため）
        self.args.waypoints, self.args.route = self.args.out_waypoints, self.args.out_route
        return dict(ok=True, saved=[self.args.out_waypoints, self.args.out_route], backups=backups,
                    count=len(wps), route=len(route))

    def render(self, wps, route, skip):
        h = self.header
        L = ['waypoint_server:',
             '  scale: ' + fmt_num(h['scale']),
             '  position:'] + ['    %s: %s' % (k, fmt_num(h['position'][k])) for k in 'xyz'] + \
            ['  euler_angles:'] + ['    %s: %s' % (k, fmt_num(h['euler_angles'][k])) for k in 'xyz'] + \
            ['  waypoints:']
        for w in wps:
            x, y, z, yaw = self.to_file(h, float(w['x']), float(w['y']), float(w['z']), float(w['yaw']))
            L += ['    - id: ' + w['id'],
                  '      position:',
                  '        x: ' + fmt_num(x), '        y: ' + fmt_num(y), '        z: ' + fmt_num(z),
                  '      euler_angles:',
                  '        x: ' + fmt_num(w.get('ex', 0)), '        y: ' + fmt_num(w.get('ey', 0)),
                  '        z: ' + fmt_num(yaw)]
            props = [p for p in w.get('props') or [] if str(p.get('key', '')).strip()]
            if props:
                L.append('      properties:')
                for p in props:
                    L += ['        - key: ' + fmt_scalar(p['key'].strip()),
                          '          value: ' + fmt_scalar(str(p['value']).strip())]
        wtext = '\n'.join(L) + '\n'

        R = ['waypoint_server:', '  route:']
        R += (['    ids:'] + ['      - ' + i for i in route]) if route else ['    ids: []']
        R.append('    count_of_skip_ids: %d' % skip)
        rtext = '\n'.join(R) + '\n'

        # 書いた内容を読み戻して検証
        yaml.safe_load(wtext)
        yaml.safe_load(rtext)
        return wtext, rtext

    # ---------- autosave ----------
    def autosave(self, data):
        """編集中の状態を config/backup/autosave/ に書く（電源断対策で fsync まで行う）。
        autosave.json はエディタでの復元用、*.yaml はエディタ無しでも使える形式。"""
        os.makedirs(AUTOSAVE_DIR, exist_ok=True)
        now = datetime.datetime.now()
        state = dict(saved_at=now.strftime('%Y-%m-%d %H:%M:%S'), clean=False,
                     base=dict(waypoints=self.args.waypoints, route=self.args.route,
                               waypoints_out=self.args.out_waypoints, route_out=self.args.out_route),
                     waypoints=data['waypoints'], route=data['route'], skip=int(data.get('skip', 0)))
        cur = os.path.join(AUTOSAVE_DIR, 'autosave.json')
        if os.path.exists(cur):  # 1世代前も残す
            shutil.copy2(cur, os.path.join(AUTOSAVE_DIR, 'autosave_prev.json'))
        write_durable(cur, json.dumps(state, ensure_ascii=False))
        try:
            wtext, rtext = self.render(data['waypoints'], data['route'], int(data.get('skip', 0)))
            write_durable(os.path.join(AUTOSAVE_DIR, 'waypoints_autosave.yaml'), wtext)
            write_durable(os.path.join(AUTOSAVE_DIR, 'routes_autosave.yaml'), rtext)
        except Exception as e:
            print('warning: autosave yaml:', e)
        return dict(ok=True, saved_at=state['saved_at'])

    def get_autosave(self):
        path = os.path.join(AUTOSAVE_DIR, 'autosave.json')
        if not os.path.exists(path):
            return None
        with open(path) as f:
            return json.load(f)

    def mark_autosave_saved(self):
        """正式に保存したら、自動保存は復元対象から外す（ファイルは残す）"""
        path = os.path.join(AUTOSAVE_DIR, 'autosave.json')
        if os.path.exists(path):
            try:
                with open(path) as f:
                    st = json.load(f)
                st['clean'] = True
                write_durable(path, json.dumps(st, ensure_ascii=False))
            except Exception as e:
                print('warning: autosave mark:', e)

    def save_as(self, data):
        name = str(data.get('name', '')).strip()
        if name.endswith('.yaml'):
            name = name[:-5]
        if not re.fullmatch(r'[A-Za-z0-9_.\-]+', name):
            raise ValueError('ファイル名は英数字と _ - . のみにしてください')
        wp = os.path.join(CFG, 'waypoints', name + '.yaml')
        rt = os.path.join(CFG, 'routes', name + '.yaml')
        exists = [p for p in (wp, rt) if os.path.exists(p)]
        if exists and not data.get('overwrite'):
            return dict(ok=False, exists=exists, error='同名のファイルがあります')
        old = (self.args.out_waypoints, self.args.out_route)
        self.args.out_waypoints, self.args.out_route = wp, rt
        try:
            res = self.save(data)
        except Exception:
            self.args.out_waypoints, self.args.out_route = old
            raise
        # 以降の「保存」「再読込」はこの新しいファイルを対象にする
        self.args.waypoints, self.args.route = wp, rt
        res['config_switched'] = self.switch_config(name) if data.get('switch_config') else False
        return res

    def switch_config(self, name):
        """waypoint_server.yaml の有効な waypoints_file / route_file 行をコメントにして新しい行を足す"""
        path = os.path.join(CFG, 'waypoint_server.yaml')
        with open(path) as f:
            lines = f.read().split('\n')
        new = {'waypoints_file': '$(find waypoint_server)/config/waypoints/%s.yaml' % name,
               'route_file': '$(find waypoint_server)/config/routes/%s.yaml' % name}
        out = []
        for ln in lines:
            key = ln.split(':', 1)[0]
            if key in new and not ln.startswith('#'):
                out.append('#' + ln)
                out.append('%s: %s' % (key, new[key]))
            else:
                out.append(ln)
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        bdir = os.path.join(CFG, 'backup', stamp)
        os.makedirs(bdir, exist_ok=True)
        shutil.copy2(path, os.path.join(bdir, 'waypoint_server.yaml'))
        with open(path, 'w') as f:
            f.write('\n'.join(out))
        return True


def make_handler(store):
    html_path = os.path.join(HERE, 'index.html')

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def send(self, code, body, ctype):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            try:
                if self.path in ('/', '/index.html'):
                    with open(html_path, 'rb') as f:
                        self.send(200, f.read(), 'text/html; charset=utf-8')
                elif self.path == '/map.png':
                    self.send(200, store.map_png, 'image/png')
                elif self.path == '/api/data':
                    self.send(200, json.dumps(store.load_data()).encode(), 'application/json')
                elif self.path == '/api/autosave':
                    a = store.get_autosave()
                    self.send(200, json.dumps(a or {}).encode(), 'application/json')
                else:
                    self.send(404, b'not found', 'text/plain')
            except Exception as e:
                self.send(500, json.dumps(dict(ok=False, error=str(e))).encode(), 'application/json')

        def do_POST(self):
            if self.path not in ('/api/save', '/api/save_as', '/api/autosave'):
                return self.send(404, b'not found', 'text/plain')
            try:
                n = int(self.headers.get('Content-Length', 0))
                body = json.loads(self.rfile.read(n))
                if self.path == '/api/autosave':
                    return self.send(200, json.dumps(store.autosave(body)).encode(), 'application/json')
                res = store.save(body) if self.path == '/api/save' else store.save_as(body)
                if not res.get('ok'):
                    return self.send(409, json.dumps(res).encode(), 'application/json')
                print('saved: %d waypoints, route %d  (backup: %s)' % (res['count'], res['route'], res['backups']))
                self.send(200, json.dumps(res).encode(), 'application/json')
            except Exception as e:
                self.send(400, json.dumps(dict(ok=False, error=str(e))).encode(), 'application/json')

    return H


def main():
    global SRC, CFG, AUTOSAVE_DIR
    ap = argparse.ArgumentParser(description='オフライン waypoint エディタ')
    ap.add_argument('--ws-src', default=SRC, help='catkin ワークスペースの src（既定: このリポジトリの親ディレクトリ）')
    ap.add_argument('--nav-launch', help='地図を読む launch（既定: $(find %s)/%s の arg map_file）' % DEFAULT_NAV_LAUNCH)
    ap.add_argument('--wp-launch', help='waypoint / route / reconfigure を読む launch（既定: $(find %s)/%s）' % DEFAULT_WP_LAUNCH)
    ap.add_argument('--config-dir', help='「名前を付けて保存」の保存先とバックアップ先（既定: launch の config_file があるディレクトリ）')
    ap.add_argument('--map', help='map_server の yaml（既定: launch から）')
    ap.add_argument('--waypoints', help='読み込む waypoints yaml（既定: launch の waypoint_server.yaml から）')
    ap.add_argument('--route', help='読み込む route yaml（既定: launch の waypoint_server.yaml から）')
    ap.add_argument('--out-waypoints', help='保存先 waypoints yaml（省略時は --waypoints と同じ）')
    ap.add_argument('--out-route', help='保存先 route yaml（省略時は --route と同じ）')
    ap.add_argument('--reconfig',
                    help='waypoint_reconfigure の設定（参照 id を保護）。既定: launch の reconfig_file。'
                         'ファイルパスか git:<ref>:<path>。空文字で無効')
    ap.add_argument('--reconfig-repo', help='git:... の読み出し元リポジトリ（既定: <ws-src>/waypoint_manager）')
    ap.add_argument('--map-changer-dir', help='map_changer の config（既定: <ws-src>/map_changer/config）。空文字で無効')
    ap.add_argument('--port', type=int, default=8765)
    ap.add_argument('--no-browser', action='store_true')
    args = ap.parse_args()

    SRC = os.path.abspath(args.ws_src)
    origin = {}
    if not (args.map and args.waypoints and args.route and args.reconfig is not None and args.config_dir):
        try:
            found, origin = resolve_from_launch(SRC, args.nav_launch, args.wp_launch)
        except Exception as e:
            sys.exit('launch から地図・waypoint を読めませんでした: %s\n'
                     '--map / --waypoints / --route などで直接指定してください（--help 参照）。' % e)
        for k in ('map', 'waypoints', 'route', 'config_dir'):
            if getattr(args, k) is None and k in found:
                setattr(args, k, found[k])
            elif getattr(args, k) is not None:
                origin[k] = '引数'
        if args.reconfig is None:
            args.reconfig = found.get('reconfig', '')
        else:
            origin['reconfig'] = '引数'
    CFG = os.path.abspath(args.config_dir or os.path.join(SRC, 'waypoint_manager', 'waypoint_server', 'config'))
    AUTOSAVE_DIR = os.path.join(CFG, 'backup', 'autosave')
    for k in ('map', 'waypoints', 'route'):
        if not getattr(args, k):
            sys.exit('--%s が決まりません（launch に無い）。引数で指定してください。' % k)
    args.reconfig_repo = args.reconfig_repo or os.path.join(SRC, 'waypoint_manager')
    if args.map_changer_dir is None:
        args.map_changer_dir = os.path.join(SRC, 'map_changer', 'config')
    for k in ('map', 'waypoints', 'route'):
        setattr(args, k, os.path.abspath(getattr(args, k)))
    missing = ['  --%-10s %s' % (k, getattr(args, k)) for k in ('map', 'waypoints', 'route')
               if not os.path.exists(getattr(args, k))]
    if missing:
        sys.exit('次のファイルが見つかりません。引数で場所を指定してください（--help 参照）:\n' + '\n'.join(missing))
    args.out_waypoints = os.path.abspath(args.out_waypoints or args.waypoints)
    args.out_route = os.path.abspath(args.out_route or args.route)

    store = Store(args)
    store.load_data()  # 起動時に読めるか確認
    url = 'http://127.0.0.1:%d/' % args.port
    try:
        srv = ThreadingHTTPServer(('127.0.0.1', args.port), make_handler(store))
    except OSError as e:
        if e.errno != 98:  # EADDRINUSE
            raise
        sys.exit('ポート %d は使用中です。エディタが既に起動しているなら、そのまま %s を開いてください。\n'
                 '別のエディタを並べて起動するなら --port で別の番号を指定してください（例: --port %d）。'
                 % (args.port, url, args.port + 1))
    via = lambda k: '  [%s]' % origin[k] if k in origin else ''
    print('map       :', args.map + via('map'))
    print('waypoints :', args.waypoints, '->', args.out_waypoints, via('waypoints'))
    print('route     :', args.route, '->', args.out_route, via('route'))
    print('reconfig  :', (args.reconfig or '(なし)') + via('reconfig'), '(%d areas)' % len(store.reconfig_areas))
    print('map_changer:', args.map_changer_dir or '(なし)', '(%d 点)' % len(store.map_changer_ids))
    print('保存/backup:', CFG)
    print('open', url, '(Ctrl+C で終了)')
    if not args.no_browser:
        webbrowser.open(url)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
