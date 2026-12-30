"""Create self-contained Keil targets from the locally installed MDK template."""
from pathlib import Path
import copy, xml.etree.ElementTree as ET
root = Path(__file__).resolve().parents[1]
out = root / 'firmware/keil'
out.mkdir(parents=True, exist_ok=True)
template = Path(r'C:\Keil_v5\ARM\PACK\Keil\STM32F1xx_DFP\2.2.0\Boards\Keil\MCBSTM32E\Blinky\Blinky.uvprojx')
tree = ET.parse(template)
project = tree.getroot()
targets = project.find('Targets')
target = copy.deepcopy(targets.findall('Target')[1])
targets.clear(); targets.append(target)
for child in list(project):
    if child.tag not in ('SchemaVersion', 'Header', 'Targets'): project.remove(child)
def setv(path, value):
    p = target
    for part in path.split('/'):
        n = p.find(part)
        if n is None: n = ET.SubElement(p, part)
        p = n
    p.text = str(value)
setv('TargetName','MSPM0G3507_Bench')
setv('pCCUsed','6070000::V6.7::ARMCLANG'); setv('uAC6',1)
tc = 'TargetOption/TargetCommonOption/'
for key, value in {
    'Device':'MSPM0G3507', 'Vendor':'Texas Instruments',
    'PackID':'TexasInstruments.MSPM0G1X0X_G3X0X_DFP.1.3.1',
    'PackURL':'https://software-dl.ti.com/msp430/esd/MSPM0-CMSIS/MSPM0G1X0X_G3X0X/latest/exports/',
    'Cpu':'IRAM(0x20200000,0x8000) IROM(0x00000000,0x20000) CPUTYPE("Cortex-M0+") CLOCK(32000000) ELITTLE',
    'FlashDriverDll':'','RegisterFile':'','SFDFile':'','RegisterFilePath':'','DBRegisterFilePath':'',
    'OutputDirectory':'.\\Objects\\', 'OutputName':'robot_mspm0', 'CreateHexFile':1,
    'CreateExecutable':1, 'ListingPath':'.\\Listings\\', 'SelectedForBatchBuild':1,
    'TargetStatus/InvalidFlash':0,
}.items(): setv(tc+key,value)
for name in ['BeforeMake','BeforeCompile','AfterMake']:
    for i in (1,2):
        setv(tc+name+'/RunUserProg'+str(i),0); setv(tc+name+'/UserProg'+str(i)+'Name','')
arm = 'TargetOption/TargetArmAds/'
setv(arm+'ArmAdsMisc/AdsCpuType','"Cortex-M0+"')
setv(arm+'ArmAdsMisc/useUlib',1)
setv(arm+'ArmAdsMisc/mOS',0)
for mem in target.findall('.//OnChipMemories/*'):
    name = mem.tag
    start, size = ('0x0','0x0')
    if name in ('IROM','OCR_RVCT4'): start,size='0x00000000','0x20000'
    if name in ('IRAM','OCR_RVCT9'): start,size='0x20200000','0x8000'
    if mem.find('StartAddress') is not None: mem.find('StartAddress').text=start
    if mem.find('Size') is not None: mem.find('Size').text=size
inc = '..\\include;..\\lib\\k230_protocol;..\\lib\\hiwonder_bus;..\\vendor\\mspm0_sdk\\source;..\\vendor\\mspm0_sdk\\source\\third_party\\CMSIS\\Core\\Include'
for key,val in {'Optim':2,'wLevel':3,'uC99':1,'v6Lang':1,'VariousControls/MiscControls':'-std=c99',
    'VariousControls/Define':'__MSPM0G3507__','VariousControls/IncludePath':inc}.items(): setv(arm+'Cads/'+key,val)
setv(arm+'Aads/VariousControls/Define','__MICROLIB')
setv(arm+'Aads/VariousControls/IncludePath','')
for key,val in {'umfTarg':0,'ScatterFile':'.\\robot_mspm0.sct','Misc':'','TextAddressRange':'0x0','DataAddressRange':'0x20200000'}.items(): setv(arm+'LDads/'+key,val)
for key,val in {'Simulator/UseSimulator':1,'Target/UseTarget':0,'RunDebugAfterBuild':0,
    'TargetDlls/InitializationFile':'','TargetDlls/Driver':'BIN\\CMSIS_AGDI.dll'}.items(): setv('TargetOption/DebugOption/'+key,val)
setv('TargetOption/Utilities/Flash1/UpdateFlashBeforeDebugging',0)
setv('TargetOption/Utilities/Flash2','BIN\\CMSIS_AGDI.dll')
for part in ['Sim','Target']:
    setv('TargetOption/DllOption/'+part+'DlgDllArguments','-pCM0+')
groups=target.find('Groups'); groups.clear()
source = '..\\vendor\\mspm0_sdk\\source\\ti\\driverlib\\'
for name,paths in {
 'Application':['..\\src\\main.c','..\\src\\board_mspm0.c','..\\include\\app_config.h','..\\include\\board.h'],
 'Protocols':['..\\lib\\k230_protocol\\k230_protocol.c','..\\lib\\hiwonder_bus\\hiwonder_bus.c'],
 'Robot workflow':['..\\src\\robot_config.c','..\\src\\robot_workflow.c','..\\src\\robot_console.c',
                   '..\\include\\robot_config.h','..\\include\\robot_workflow.h','..\\include\\robot_console.h'],
 'TI DriverLib':[source+'dl_uart.c', source+'dl_timer.c'],
 'Startup':['startup_mspm0g350x_uvision.s'],
}.items():
    g=ET.SubElement(groups,'Group'); ET.SubElement(g,'GroupName').text=name
    files=ET.SubElement(g,'Files')
    for path in paths:
        f=ET.SubElement(files,'File'); ET.SubElement(f,'FileName').text=path.split('\\')[-1]
        ET.SubElement(f,'FileType').text='2' if path.endswith('.s') else ('1' if path.endswith('.c') else '5')
        ET.SubElement(f,'FilePath').text=path
ET.indent(tree, space='  ')
tree.write(out/'robot_mspm0.uvprojx',encoding='utf-8',xml_declaration=True)
startup=root/'firmware/vendor/mspm0_sdk/source/ti/devices/msp/m0p/startup_system_files/keil/startup_mspm0g350x_uvision.s'
(out/startup.name).write_text(startup.read_text().replace('0x00000100','0x00000800',1),encoding='ascii')
(out/'robot_mspm0.sct').write_text('''; MSPM0G3507: MAIN flash only; no NONMAIN/BCR/BSL configuration writes.
LR_IROM1 0x00000000 0x00020000 {
  ER_IROM1 0x00000000 ALIGNALL 8 0x00020000 {
    *.o (RESET, +First)
    *(InRoot$$Sections)
    .ANY (+RO)
    .ANY (+XO)
  }
  RW_IRAM1 0x20200000 0x00008000 {
    .ANY (+RW +ZI)
  }
}
''',encoding='ascii')
print('Created MSPM0G3507 project with local sources.')
