#!/usr/bin/python3
"""One-operation privileged helper. Secrets enter through stdin, never argv/files/logs."""
import json
import os
import select
import sys
import time
import uuid

import dbus

BUS = 'org.freedesktop.NetworkManager'
MANAGER = '/org/freedesktop/NetworkManager'
SETTINGS = MANAGER+'/Settings'
DEVICE = 'wlP1p1s0'
SSID = 'ttuwifi'
CA = '/etc/ssl/certs/ca-certificates.crt'
WINDOW = 120


def emit(state, message, **extra):
    print(json.dumps(dict(state=state, message=message, **extra), ensure_ascii=False), flush=True)


def profile(identity, password, connection_id):
    return {
        'connection': {'id': 'ttuwifi', 'uuid': connection_id,
                       'type': '802-11-wireless', 'interface-name': DEVICE,
                       'autoconnect': dbus.Boolean(False)},
        '802-11-wireless': {'ssid': dbus.ByteArray(SSID.encode()), 'mode': 'infrastructure'},
        '802-11-wireless-security': {'key-mgmt': 'wpa-eap'},
        '802-1x': {'eap': dbus.Array(['peap'], signature='s'), 'identity': identity,
                  'password': password, 'password-flags': dbus.UInt32(0),
                  'phase2-auth': 'mschapv2',
                  'ca-cert': dbus.ByteArray(('file://'+CA+'\0').encode()),
                  'domain-suffix-match': 'ttu.edu.tw'},
        'ipv4': {'method': 'auto'}, 'ipv6': {'method': 'auto'},
    }


def main():
    if os.geteuid() != 0:
        emit('error', '需要 Orin 系統管理員驗證。')
        return 1
    emit('auth_ready', '系統驗證完成。')
    raw = sys.stdin.readline(8193)
    try:
        credentials = json.loads(raw)
        identity, password = credentials['identity'], credentials['password']
        if (not isinstance(identity, str) or not identity.strip() or len(identity) > 256 or
                not isinstance(password, str) or not password or len(password) > 256 or
                any(c in identity+password for c in '\0\r\n')):
            raise ValueError('Invalid credentials')
    except (ValueError, KeyError, TypeError):
        emit('error', '帳號或密碼格式不正確。')
        return 1
    bus = dbus.SystemBus()
    manager_obj = bus.get_object(BUS, MANAGER)
    nm = dbus.Interface(manager_obj, BUS)
    settings_api = dbus.Interface(bus.get_object(BUS, SETTINGS), BUS+'.Settings')
    checkpoint = connection = None
    committed = False
    try:
        device_path = nm.GetDeviceByIpIface(DEVICE)
        device = bus.get_object(BUS, device_path)
        wifi = dbus.Interface(device, BUS+'.Device.Wireless')
        props = dbus.Interface(device, 'org.freedesktop.DBus.Properties')
        emit('scanning', '正在尋找 ttuwifi，原本連線仍保持。')
        try:
            wifi.RequestScan({'ssids': dbus.Array([dbus.ByteArray(SSID.encode())], signature='ay')})
        except dbus.DBusException:
            pass  # A scan already in progress can be used as well.
        found = False
        for _ in range(12):
            for ap in wifi.GetAllAccessPoints():
                ap_props = dbus.Interface(bus.get_object(BUS, ap), 'org.freedesktop.DBus.Properties')
                if bytes(ap_props.Get(BUS+'.AccessPoint', 'Ssid')) == SSID.encode():
                    found = True
                    break
            if found:
                break
            time.sleep(1)
        if not found:
            emit('error', '目前 Orin 掃描不到 ttuwifi。請確認位於校園 Wi-Fi 覆蓋範圍，再重試；原連線未切換。')
            return 1
        # Keep trial credentials in NetworkManager memory only until the user confirms.
        connection_id = str(uuid.uuid4())
        connection_path = settings_api.AddConnectionUnsaved(profile(identity.strip(), password, connection_id))
        connection = dbus.Interface(bus.get_object(BUS, connection_path), BUS+'.Settings.Connection')
        credentials.clear(); raw = identity = password = None
        checkpoint = nm.CheckpointCreate(dbus.Array([device_path], signature='o'), dbus.UInt32(WINDOW), dbus.UInt32(0))
        deadline = time.monotonic()+WINDOW
        emit('connecting', '正在切換至 ttuwifi；若失聯，約 2 分鐘後自動恢復原連線。', timeout=WINDOW)
        active_path = nm.ActivateConnection(connection_path, device_path, dbus.ObjectPath('/'))
        active = dbus.Interface(bus.get_object(BUS, active_path), 'org.freedesktop.DBus.Properties')
        connected = False
        for _ in range(55):
            state = int(active.Get(BUS+'.Connection.Active', 'State'))
            if state == 2 and str(props.Get(BUS+'.Device', 'ActiveConnection')) == str(active_path):
                connected = True
                break
            if state == 4:
                break
            time.sleep(1)
        if not connected:
            raise RuntimeError('校園認證或取得 IP 失敗。請檢查無線網路帳密；系統會恢復原連線。')
        emit('confirm', '已連上 ttuwifi。確認此頁仍可更新後，請按「保留連線」；逾時會恢復原網路。',
             remaining=max(0, int(deadline-time.monotonic())))
        remaining = max(0, deadline-time.monotonic()-3)
        readable, _, _ = select.select([sys.stdin], [], [], remaining)
        answer = json.loads(sys.stdin.readline(1024)) if readable else {}
        if answer.get('confirm') is not True:
            raise RuntimeError('未確認保留，恢復原本網路。')
        if time.monotonic() >= deadline-2:
            raise RuntimeError('確認時間已過，請重新連線。')
        if str(props.Get(BUS+'.Device', 'ActiveConnection')) != str(active_path):
            raise RuntimeError('ttuwifi 已中斷，恢復原本網路。')
        # Save before destroying the checkpoint; a save failure can still roll back.
        configured = connection.GetSettings()
        configured['connection']['autoconnect'] = dbus.Boolean(True)
        # Update persists an unsaved connection and retains its stored secrets.
        secrets = connection.GetSecrets('802-1x')
        configured['802-1x'].update(secrets.get('802-1x', {}))
        connection.Update(configured)
        nm.CheckpointDestroy(checkpoint)
        checkpoint = None
        committed = True
        emit('done', 'ttuwifi 已連線並儲存。以後可自動連接；原本的熱點設定也保留。')
        return 0
    except (RuntimeError, ValueError) as exc:
        emit('restoring', str(exc))
        return 1
    except Exception:
        # Do not print exception payloads that might contain authentication data.
        emit('restoring', '連線未完成，正在恢復原網路。請檢查校園帳密與訊號後重試。')
        return 1
    finally:
        if not committed:
            if checkpoint is not None:
                try:
                    nm.CheckpointRollback(checkpoint)
                except dbus.DBusException:
                    pass  # The NetworkManager deadline may already have rolled back.
                try:
                    nm.CheckpointDestroy(checkpoint)
                except dbus.DBusException:
                    pass
            if connection is not None:
                try:
                    connection.Delete()
                except dbus.DBusException:
                    pass


if __name__ == '__main__':
    sys.exit(main())
