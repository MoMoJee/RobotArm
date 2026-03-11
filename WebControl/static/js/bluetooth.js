/**
 * bluetooth.js — Web Bluetooth API 封装
 *
 * 提供：connect / disconnect / sendAngles / onStateUpdate
 *
 * BLE 协议:
 *   Service  : 12345678-1234-1234-1234-123456789abc
 *   CMD_CHAR : 12345678-1234-1234-1234-123456789a01  (Write — 4 bytes)
 *   STATE_CHAR: 12345678-1234-1234-1234-123456789a02 (Notify — 4 bytes)
 */

const BLE_SERVICE_UUID = "12345678-1234-1234-1234-123456789abc";
const BLE_CMD_CHAR_UUID = "12345678-1234-1234-1234-123456789a01";
const BLE_STATE_CHAR_UUID = "12345678-1234-1234-1234-123456789a02";

class BluetoothManager {
  constructor() {
    this.device = null;
    this.server = null;
    this.cmdChar = null;
    this.stateChar = null;
    this.connected = false;
    this._onState = null; // callback(Uint8Array[4])
    this._onConnectionChange = null; // callback(bool)
  }

  /** 注册状态更新回调 */
  onStateUpdate(cb) {
    this._onState = cb;
  }

  /** 注册连接状态回调 */
  onConnectionChange(cb) {
    this._onConnectionChange = cb;
  }

  /** 扫描并连接 */
  async connect() {
    if (!navigator.bluetooth) {
      throw new Error("当前浏览器不支持 Web Bluetooth API，请使用 Chrome 或 Edge");
    }

    this.device = await navigator.bluetooth.requestDevice({
      filters: [{ services: [BLE_SERVICE_UUID] }],
    });

    this.device.addEventListener("gattserverdisconnected", () => {
      this.connected = false;
      if (this._onConnectionChange) this._onConnectionChange(false);
    });

    this.server = await this.device.gatt.connect();
    const service = await this.server.getPrimaryService(BLE_SERVICE_UUID);

    this.cmdChar = await service.getCharacteristic(BLE_CMD_CHAR_UUID);
    this.stateChar = await service.getCharacteristic(BLE_STATE_CHAR_UUID);

    // 订阅 Notify
    await this.stateChar.startNotifications();
    this.stateChar.addEventListener("characteristicvaluechanged", (e) => {
      const dv = e.target.value; // DataView
      const angles = new Uint8Array([
        dv.getUint8(0),
        dv.getUint8(1),
        dv.getUint8(2),
        dv.getUint8(3),
      ]);
      if (this._onState) this._onState(angles);
    });

    // 读一次初始值
    const initVal = await this.stateChar.readValue();
    const initAngles = new Uint8Array([
      initVal.getUint8(0),
      initVal.getUint8(1),
      initVal.getUint8(2),
      initVal.getUint8(3),
    ]);
    if (this._onState) this._onState(initAngles);

    this.connected = true;
    if (this._onConnectionChange) this._onConnectionChange(true);
  }

  /** 断开连接 */
  disconnect() {
    if (this.device && this.device.gatt.connected) {
      this.device.gatt.disconnect();
    }
    this.connected = false;
    if (this._onConnectionChange) this._onConnectionChange(false);
  }

  /**
   * 发送角度指令
   * @param {number[]} angles — [As, Bs, Cs, Gs]，每个 0-255
   */
  async sendAngles(angles) {
    if (!this.connected || !this.cmdChar) return;
    const buf = new Uint8Array(angles);
    await this.cmdChar.writeValueWithResponse(buf.buffer);
  }
}

export { BluetoothManager };
