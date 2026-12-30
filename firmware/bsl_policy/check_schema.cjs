/* Offline SDK schema check only. No SysConfig runtime, CRC generation or I/O to a board. */
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const assert = require('node:assert/strict');
const crypto = require('node:crypto');
const root = __dirname;
const ref = path.join(root, 'reference');
const manifest = JSON.parse(fs.readFileSync(path.join(ref, 'SOURCE_MANIFEST.json'), 'utf8'));
for (const item of manifest.files) {
  const actual = crypto.createHash('sha256').update(fs.readFileSync(path.join(ref, item.file))).digest('hex');
  assert.equal(actual, item.sha256, `Official reference hash changed: ${item.file}`);
}
// Minimal known G3507 pins let the official schema derive default BSL choices.
// This mock is not the complete SysConfig package/pinmux model.
const pin = (name, cm, functionName) => ({
  name, designSignalName: name, iomux_pincm: String(cm),
  mux: {muxSetting: [
    {mode: '1', peripheralPin: {name: `GPIO${name[1]}.${name.slice(2)}`, peripheralName: name}},
    ...(functionName ? [{mode: functionName.startsWith('UART') ? '2' : '3',
      peripheralPin: {name: functionName, peripheralName: name}}] : [])
  ]}
});
const pins = [pin('PA0',1,'I2C0.SDA'),pin('PA1',2,'I2C0.SCL'),
  pin('PA10',21,'UART0.TX'),pin('PA11',22,'UART0.RX'),pin('PA18',40)];
const common = new Proxy({
  getDeviceFamily: () => 'MSPM0G1X0X_G3X0X',
  getAttribute: (p, name) => p[name],
  getGPIOPort: name => `GPIO${name[1]}`,
  getGPIONumber: name => Number(name.match(/^P[A-C](\d+)/)[1]),
  getPinCMAlt: name => pins.find(p => p.name === name).iomux_pincm,
  isCName: name => /^[A-Za-z_]\w*$/.test(name)
}, {get(o,k) {
  if (k in o) return o[k];
  if (String(k).startsWith('isDeviceFamily_PARENT_'))
    return () => k === 'isDeviceFamily_PARENT_MSPM0G1X0X_G3X0X';
  if (k === 'isUnicommUART' || k === 'isUnicommI2C') return () => false;
  throw Error(`Unexpected SDK Common dependency: ${String(k)}`);
}});
const cache = new Map();
function load(file) {
  if (cache.has(file)) return cache.get(file);
  const sandbox = {
    exports: {},
    system: {
      deviceData: {devicePins:pins},
      getScript(id) {
        if (id === '/ti/driverlib/Common.js') return common;
        if (id.endsWith('/NONMAINOptions.js')) return load('NONMAINOptions.js');
        if (id.endsWith('/NONMAINMSPM0')) return load('NONMAINMSPM0.syscfg.js');
        if (id === './sfc32.js') return {};
        throw Error(`Unexpected SDK script dependency: ${id}`);
      }
    },
    _: {filter:(a,f)=>a.filter(f),map:(a,f)=>a.map(f),find:(a,f)=>a.find(f)},
    require(id) {
      assert.match(id, /^\.\/crc\/cjs\/calculators\/crc(32|16kermit)$/);
      return {default:()=>{throw Error('CRC calculation is deliberately disabled in schema-only check');}};
    }
  };
  vm.runInNewContext(fs.readFileSync(path.join(ref,file),'utf8'),sandbox,{filename:file,timeout:2000});
  cache.set(file,sandbox.exports);
  return sandbox.exports;
}
const options = load('NONMAINOptions.js');
const moduleSchema = load('NONMAIN.syscfg.js');
const schema = new Map();
function flatten(nodes) {
  for (const node of nodes) {
    if (node.config) flatten(node.config);
    else schema.set(node.name,node);
  }
}
flatten(moduleSchema.moduleStatic.config);
const values = Object.fromEntries([...schema].map(([k,node])=>[k,node.default]));
const assigned = {};
const target = new Proxy(values, {set(o,k,v) {
  const node = schema.get(k);
  assert(node, `Unknown SDK field ${String(k)}`);
  assert(!node.getValue && !node.readOnly, `Derived/read-only field assigned: ${String(k)}`);
  assert.equal(typeof v, typeof node.default, `Type mismatch: ${String(k)}`);
  const choices = typeof node.options === 'function' ? node.options(o,{}) : node.options;
  if (choices) assert(choices.some(x=>x.name===v), `Invalid option ${String(k)}=${v}`);
  if (node.range) assert(v>=node.range[0] && v<=node.range[1], `Out of range ${String(k)}`);
  o[k]=v; assigned[k]=v; return true;
}});
const policyPath = process.argv[2] ? path.resolve(process.argv[2]) : path.join(root,'NONMAIN_BSL_ENABLED.syscfg');
vm.runInNewContext(fs.readFileSync(policyPath,'utf8'),{scripting:{addModule(id) {
  assert.equal(id,'/ti/driverlib/NONMAIN'); return target;
}}},{filename:policyPath,timeout:2000});
const required = {bslMode:true,fastBootMode:false,bslInvokePinCheck:true,bslDefaultInvokePin:true,
  uartTXPin:'PA10',uartRXPin:'PA11',bslAltConfig:false,bslFlashPluginEnable:false,
  bslSecurityConfig:'ignoreAlert',swdEnable:true,debugAccessEnable:'enabled',frMode:'enabled',meMode:'enabled',
  staticWriteProtectionMainLow:0xFFFFFFFF,staticWriteProtectionMainHigh:0xFFFFFFFF,staticWriteProtectionNonMain:false};
for (const [k,v] of Object.entries(required)) assert.equal(values[k],v,k);
assert.equal(options.BSL_SUPPORT_UART_BAUD,false);
assert.equal(options.BSL_UART_INSTANCE,'UART0');
assert.equal(Number(options.BSL_UART_TX_PINCM),21);
assert.equal(Number(options.BSL_UART_RX_PINCM),22);
assert.equal(Number(options.BSL_INVOKE_PIN_PINCM),40);
assert.equal(options.SUPPORT_PW_HASH,false);
assert.equal(schema.get('bslInvokePinData0').getValue(values),0xA8);
assert.equal(schema.get('bslInvokePinData1').getValue(values),18);
assert.equal(schema.get('uartTXPadNum').getValue(values),21);
assert.equal(schema.get('uartRXPadNum').getValue(values),22);
assert.equal(schema.get('uartTXMux').getValue(values),2);
assert.equal(schema.get('uartRXMux').getValue(values),2);
assert.equal(values.bslEnableReadOut,false);
for (let i=0;i<8;i++) {
  assert(!Object.hasOwn(assigned,`bslPW${i}`));
  assert.equal(values[`bslPW${i}`],0xFFFFFFFF);
}
assert(!Object.hasOwn(assigned,'bootCRC') && !Object.hasOwn(assigned,'bslCRC'));
console.log(JSON.stringify({
  result:'PASS',kind:'official-schema-with-mocked-device-context',sdk_commit:manifest.commit,
  official_reference_hashes_verified:manifest.files.length,assigned_fields:assigned,
  invoke_pin:'PA18 active HIGH (derived pinData0=0xA8, pinData1=18)',
  bsl_uart:'UART0 PA10 TX / PA11 RX; G3507 ROM initial 9600 fixed',
  password_fields_assigned:false,password_default:'32 bytes FF; NOT a readback or preservation of unknown target values',
  sysconfig_generated:false,crc_generated:false,compiled:false,hardware_accessed:false,
  limits:'Minimal device-data mock: full SysConfig generation, package pinmux and final NONMAIN CRC/layout are not verified.'
},null,2));
