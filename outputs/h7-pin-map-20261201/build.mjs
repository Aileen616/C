import fs from 'node:fs/promises';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { Workbook, SpreadsheetFile } from '@oai/artifact-tool';

const out = path.dirname(fileURLToPath(import.meta.url));
const root = path.resolve(out, '../..');
const filename = 'H7引脚与外设对应表_2026-12-01.xlsx';
const sources = {};
for (const file of ['C.ioc','Core/Inc/main.h','Core/Inc/motor.h','Core/Src/gpio.c','Core/Src/tim.c','Core/Src/spi.c','Core/Src/usart.c','Core/Src/main.c','Core/Src/motor.c','Core/Src/imu.c','Core/Src/pico_link.c','Core/Inc/usb_debug.h','Core/Inc/hmi.h','tools/pico2w/README.md','tools/pico2w/main.py','CMakeLists.txt','USB_DEVICE/Target/usbd_conf.c']) {
  sources[file] = await fs.readFile(path.join(root, file), 'utf8');
}
const ioc = Object.fromEntries(sources['C.ioc'].split(/\r?\n/).filter(s => s.includes('=')).map(s => {
  const n=s.indexOf('='); return [s.slice(0,n).replaceAll('\\ ', ' '),s.slice(n+1)];
}));
const config = new Map();
for (const [key,value] of Object.entries(ioc)) {
  const match=key.match(/^(P[A-Z]\d+)(?: \([^)]*\))?\.Signal$/);
  if (match) {
    const prefix=key.slice(0,-7);
    config.set(match[1], {signal:value.replace(/^S_/, '').replace('_ETR',''), label:ioc[prefix+'.GPIO_Label'] || '', prefix});
  }
}
const ref=(file,match) => {
  const line=sources[file].split(/\r?\n/).findIndex(s=>s.includes(match))+1;
  if (!line) throw new Error(`Missing source ${file}: ${match}`);
  return `${path.basename(file)}:${line}`;
};
const rows=[], citations=[];
function add(module,pin,direction,connection,remark,refs,override) {
  const p=config.get(pin);
  if (!p) throw new Error(`Unknown IOC pin ${pin}`);
  const signal=override || (p.signal==='GPIO_Output'?'GPIO 输出':p.signal==='GPXTI4'?'EXTI4':p.signal.replace('DEBUG_JTMS-','').replace('DEBUG_JTCK-',''));
  rows.push([module,pin,signal,p.label||'—',direction,connection,remark]);
  citations.push([ref('C.ioc',p.prefix.replaceAll(' ', '\\ ')+'.Signal='), ...refs]);
}
const pico=[ref('Core/Src/pico_link.c','void PicoLink_Init'),ref('tools/pico2w/main.py','tx=machine.Pin(12)'),ref('tools/pico2w/README.md','| GP12 /')];
add('Pico 2 W','PB10','输出','Pico GP1 / UART0 RX','AF7，上拉；H7 排针 H2-14',pico);
add('Pico 2 W','PB11','输入','Pico GP12 / UART0 TX','AF7，上拉；H7 排针 H2-11',pico);
const uart=[ref('Core/Src/usart.c','void HAL_UART_MspInit')];
add('蓝牙模块','PD5','输出','蓝牙 RX','AF7，无上下拉；9600 8N1',uart);
add('蓝牙模块','PD6','输入','蓝牙 TX','AF7，无上下拉；9600 8N1',uart);
add('八路循迹模块','PE8','输出','循迹模块 RX','AF7，无上下拉；115200 8N1',uart);
add('八路循迹模块','PE7','输入','循迹模块 TX','AF7，无上下拉；115200 8N1',uart);
add('串口屏 HMI','PE1','输出','串口屏 RX','AF8，无上下拉；115200 8N1',uart);
add('串口屏 HMI','PE0','输入','串口屏 TX','AF8，无上下拉；115200 8N1',uart);
const spi=[ref('Core/Src/spi.c','void HAL_SPI_MspInit')];
add('BMI088 IMU','PE12','输出','IMU SCK','AF5，无上下拉；SPI4 时钟',spi);
add('BMI088 IMU','PE6','输出','IMU SDI / MOSI','AF5，无上下拉；H7 发送',spi);
add('BMI088 IMU','PE5','输入','IMU SDO / MISO','AF5，无上下拉；H7 接收',spi);
add('BMI088 IMU','PC0','输出','陀螺仪 CS_G','推挽；低有效，空闲高',[ref('Core/Src/imu.c','static bool transfer')]);
add('BMI088 IMU','PA4','输出','加速度计 CS_A','推挽；保持高，加速度计未采集',[ref('Core/Src/imu.c','PA4 保持高电平')]);
add('BMI088 IMU','PD4','输入','陀螺仪 INT3','上升沿中断，下拉；新数据通知',[ref('Core/Src/gpio.c','GPIO_MODE_IT_RISING'),ref('Core/Src/imu.c','GYRO_REG_INT_MAP')]);

const wheels=[
  {name:'左前轮 U5',pins:['PE3','PE4','PA6','PA15','PB3'],timer:'TIM2',af:1,tag:'U5 左前'},
  {name:'右前轮 U7',pins:['PA5','PC4','PB0','PA8','PE11'],timer:'TIM1',af:1,tag:'U7 右前'},
  {name:'左后轮 U6',pins:['PE10','PC1','PA7','PA0','PA1'],timer:'TIM5',af:2,tag:'U6 左后'},
  {name:'右后轮 U8',pins:['PC5','PD10','PB1','PC6','PC7'],timer:'TIM8',af:3,tag:'U8 右后'}
];
for (const w of wheels) {
  const refs=[ref('Core/Src/motor.c',w.tag),ref('Core/Src/tim.c','void HAL_TIM_Encoder_MspInit'),ref('Core/Src/gpio.c','void MX_GPIO_Init')];
  add(w.name,w.pins[0],'输出','电机驱动 IN1','推挽，无上下拉；初始高',refs);
  add(w.name,w.pins[1],'输出','电机驱动 IN2','推挽，无上下拉；初始高',refs);
  add(w.name,w.pins[2],'输出','电机驱动 PWM','AF2；20 kHz，启动占空比 0',refs);
  add(w.name,w.pins[3],'输入','编码器 A 相',`AF${w.af}，无上下拉；${w.timer} 编码器`,refs);
  add(w.name,w.pins[4],'输入','编码器 B 相',`AF${w.af}，无上下拉；${w.timer} 编码器`,refs);
}
add('SWD 调试','PA13','双向','下载器 SWDIO','保留给 SWD 下载/调试',[ref('Core/Src/gpio.c','DEBUG_JTMS-SWDIO')]);
add('SWD 调试','PA14','输入','下载器 SWCLK','保留给 SWD 下载/调试',[ref('Core/Src/gpio.c','DEBUG_JTCK-SWCLK')]);

if (new Set(rows.map(r=>r[1])).size !== config.size || rows.length !== config.size) throw new Error('IOC pin coverage mismatch');
for (const [,pin,,label] of rows) {
  if (label==='—') continue;
  const num=sources['Core/Inc/main.h'].match(new RegExp(`#define ${label}_Pin GPIO_PIN_(\\d+)`))?.[1];
  const port=sources['Core/Inc/main.h'].match(new RegExp(`#define ${label}_GPIO_Port GPIO([A-Z])`))?.[1];
  if (`P${port}${num}`!==pin) throw new Error(`main.h mismatch: ${label}`);
}

const wb=Workbook.create();
const main=wb.worksheets.add('引脚对应表');
const detail=wb.worksheets.add('接口与接线说明');
function setup(sheet,title,lastColumn,widths,lastRow) {
  const area=sheet.getRange(`A1:${lastColumn}${lastRow}`);
  area.format.font={name:'Helvetica Neue',size:10,color:'#22313D'};
  area.format.verticalAlignment='center';
  area.format.rowHeight=14;
  sheet.getRange('1:1').format.rowHeight=15;
  sheet.getRange('4:4').format.rowHeight=8;
  sheet.getRange('A:A').format.columnWidth=2.83203125;
  widths.forEach((w,i)=>sheet.getRangeByIndexes(0,i+1,lastRow,1).format.columnWidthPx=w);
  sheet.showGridLines=false;
  sheet.getRange('B2').values=[[title]];
  sheet.getRange('B2').format.font={name:'Helvetica Neue',size:14,bold:true,color:'#233B50'};
  sheet.getRange(`B2:${lastColumn}2`).format.borders={bottom:{style:'thin',color:'#B8CDD9'}};
  sheet.getRange('B2').format.rowHeight=24;
  sheet.getRange('B3').values=[[sheet.name]];
  sheet.getRange('B3').format.font.color='#607480';
  sheet.getRange('B3').format.rowHeight=16;
}
function note(sheet,cell,text) {
  wb.notes.add({id:`${sheet.name}:${cell}`,target:{cell:{sheetName:sheet.name,sheetId:sheet.sheetId,address:cell}},authorId:'',createdAt:'',body:{plainText:text}});
}
function header(sheet,range,values) {
  const r=sheet.getRange(range); r.values=[values];
  r.format.fill='#F2F2F2'; r.format.font.bold=true;
  r.format.horizontalAlignment='center'; r.format.verticalAlignment='center';
  r.format.rowHeight=14;
  r.format.borders={bottom:{style:'thin',color:'#B8CDD9'}};
}
function section(sheet,row,text,last='E') {
  sheet.getRange(`B${row}`).values=[[text]];
  sheet.getRange(`B${row}:${last}${row}`).format.fill='#E6EEF2';
  sheet.getRange(`B${row}:${last}${row}`).format.font.bold=true;
  sheet.getRange(`A${row}`).values=[['x']];
  sheet.getRange(`A${row}`).format.font.color='#B2BCC4';
  sheet.getRange(`B${row+1}`).format.rowHeight=6;
}
setup(main,'H7 引脚与外设对应关系','H',[122,76,138,142,76,185,260],46);
main.getRange('B5').values=[['STM32H743VGT6 / LQFP100　整理日期：2026-12-01　依据当前 C 工程配置与源码']];
main.getRange('B6').values=[['方向以 H7 为准。工程信号名中的 MOD_TX / MOD_RX 表示外部模块端方向。']];
main.getRange('B5:H6').format.font.italic=true;
main.getRange('B5:H6').format.font.color='#607480';
header(main,'B7:H7',['模块 / 轮位','H7 引脚','外设 / 通道','工程信号名','H7 方向','对端 / 用途','配置 / 备注']);
main.getRange(`B8:H${7+rows.length}`).values=rows;
main.getRange(`B8:H${7+rows.length}`).format.wrapText=true;
main.getRange(`B8:H${7+rows.length}`).format.rowHeight=14;
let group=-1,previous='';
rows.forEach((r,i)=>{
  const row=i+8;
  if (r[0]!==previous) { group++; previous=r[0]; main.getRange(`B${row}:H${row}`).format.borders={top:{style:'thin',color:'#D6E1E7'}}; }
  if (group%2===1) main.getRange(`B${row}:H${row}`).format.fill='#F5F8FA';
  main.getRange(`C${row}`).format.font.bold=true;
  note(main,`B${row}`,'来源：'+citations[i].join('；'));
});
main.getRange('B45').values=[['范围：当前应用配置的 GPIO 和保留的 SWD 引脚。复位、共地及未启用接口见“接口与接线说明”。']];
main.getRange('B45:H45').format.font.italic=true;
main.getRange('B45:H45').format.font.color='#607480';
const table=main.tables.add(`B7:H${7+rows.length}`,true,'H7PinMapping');
table.style='TableStyleLight1';
table.showFilterButton=true;
main.freezePanes.freezeRows(7);
main.freezePanes.freezeColumns(3);

setup(detail,'H7 接口参数与外部接线','E',[140,245,285,330],39);
detail.getRange('B5').values=[['参数来自当前源码。20 kHz PWM 与 250 kHz SPI 时钟按工程时钟配置计算，未作实机测量。']];
detail.getRange('B5:E5').format.font.italic=true;
detail.getRange('B5:E5').format.font.color='#607480';
header(detail,'B7:E7',['接口','用途','当前参数','配置说明']);
const interfaces=[
 ['USART3','Pico 无线烧录、命令与遥测','运行：230400 baud，8N1','PB10 TX / PB11 RX；上拉'],
 ['USART2','蓝牙通信','9600 baud，8N1','PD5 TX / PD6 RX；无上下拉'],
 ['UART7','八路循迹模块','115200 baud，8N1','PE8 TX / PE7 RX；无上下拉'],
 ['UART8','串口屏 HMI','115200 baud，8N1','PE1 TX / PE0 RX；无上下拉'],
 ['SPI4','BMI088 陀螺仪','主机，8 bit，模式 0，250 kHz','MSB 先行；软件片选；32 MHz / 128'],
 ['TIM3 CH1–CH4','四轮电机 PWM','20 kHz；PSC=0，ARR=3199','64 MHz / 3200；PWM 初始值为 0'],
 ['TIM2 CH1/CH2','U5 左前编码器','TI12 模式；ARR=65535','PA15 A 相 / PB3 B 相；滤波值 3'],
 ['TIM1 CH1/CH2','U7 右前编码器','TI12 模式；ARR=65535','PA8 A 相 / PE11 B 相；滤波值 3'],
 ['TIM5 CH1/CH2','U6 左后编码器','TI12 模式；ARR=65535','PA0 A 相 / PA1 B 相；滤波值 3'],
 ['TIM8 CH1/CH2','U8 右后编码器','TI12 模式；ARR=65535','PC6 A 相 / PC7 B 相；滤波值 3'],
 ['SWD','程序下载与调试','PA13 SWDIO / PA14 SWCLK','PA15、PB3 已用作编码器']
];
detail.getRange('B8:E18').values=interfaces;
detail.getRange('B8:E18').format.wrapText=true;
detail.getRange('B8:E18').format.rowHeight=14;
note(detail,'B8','来源：'+ref('Core/Src/pico_link.c','void PicoLink_Init')+'；'+ref('Core/Src/usart.c','void MX_UART7_Init')+'；'+ref('Core/Src/usart.c','void MX_UART8_Init')+'；'+ref('Core/Src/usart.c','void MX_USART2_UART_Init'));
note(detail,'B12','来源：'+ref('Core/Src/spi.c','void MX_SPI4_Init')+'；'+ref('C.ioc','RCC.SPI45Freq_Value=')+'。250 kHz = 32 MHz / 128。');
note(detail,'B13','来源：'+ref('Core/Src/tim.c','void MX_TIM3_Init')+'；'+ref('C.ioc','RCC.Tim2OutputFreq_Value=')+'。20 kHz = 64 MHz / (PSC+1) / (ARR+1)。');
note(detail,'B14','来源：'+ref('Core/Src/motor.c','static const WheelPins')+'；'+ref('Core/Src/tim.c','void MX_TIM1_Init')+'；'+ref('Core/Inc/motor.h','原始 AB 四倍频计数'));
note(detail,'B18','来源：'+ref('C.ioc','PA13\\ (JTMS/SWDIO).Mode=')+'；'+ref('Core/Src/tim.c','PB3 (JTDO/TRACESWO)'));
section(detail,20,'Pico 2 W 当前四线接线');
header(detail,'B22:E22',['H7 信号','H7 板上排针','Pico 端（物理脚号）','用途 / 接线说明']);
const wiring=[
 ['PB10 / TX','H2-14','GP1 / UART0 RX（2 脚）','H7 发送，Pico 接收'],
 ['PB11 / RX','H2-11','GP12 / UART0 TX（16 脚）','Pico 发送，H7 接收；GP0 当前不用'],
 ['NRST / RST','H1-7','GP3（5 脚）','低电平复位，释放时设为输入'],
 ['GND','H2-1 或 H2-2','GND（3 脚）','两板共地，各自供电']
];
detail.getRange('B23:E26').values=wiring;
detail.getRange('B23:E26').format.wrapText=true;
note(detail,'B23','来源：'+ref('tools/pico2w/README.md','## 四线接线')+'；'+ref('tools/pico2w/main.py','tx=machine.Pin(12)')+'。板上排针位置沿用工程文档，本次未重新核对原理图。');
section(detail,28,'未启用接口与接线补充');
header(detail,'B30:E30',['项目','相关引脚','当前状态','说明']);
const exceptions=[
 ['旧 USB CDC','PA11 / DM，PA12 / DP','当前应用未启用','保留旧源码；命令和遥测已转至 USART3'],
 ['加速度计','PA4 / IMU_CS_A','片选保持高，不采集加速度','BMI088 当前只采集陀螺仪角速度'],
 ['电机 STBY','驱动板接 VCC','无 H7 控制引脚','零输出时 IN1=IN2=高，PWM=0'],
 ['可选 BOOT0 线','H7 BOOT 按键的 BOOT0 端','Pico GP2（4 脚）经 1 kΩ','四线方案不接；仅作为可选恢复接线'],
 ['ROM 串口烧录','PB10 / PB11','115200 baud，8E1','区别于正常运行时的 230400 baud，8N1'],
 ['Pico 供电连接','两板 GND 相连','信号线使用 3.3 V 电平','不连接两板 3.3 V 稳压输出']
];
detail.getRange('B31:E36').values=exceptions;
detail.getRange('B31:E36').format.wrapText=true;
detail.getRange('B31:E36').format.rowHeight=14;
note(detail,'B31','来源：'+ref('Core/Inc/usb_debug.h','默认不启用旧 USB CDC')+'；'+ref('USB_DEVICE/Target/usbd_conf.c','PA11     ------>')+'；'+ref('Core/Src/main.c','PicoLink_Init();')+'；CMakeLists.txt 构建源文件列表。');
note(detail,'B32','来源：'+ref('Core/Src/imu.c','PA4 保持高电平'));
note(detail,'B33','来源：'+ref('Core/Src/motor.c','STBY 接至 VCC'));
note(detail,'B34','来源：'+ref('tools/pico2w/README.md','可选第五根线'));
note(detail,'B35','来源：'+ref('tools/pico2w/README.md','- 烧录：115200'));
note(detail,'B36','来源：'+ref('tools/pico2w/README.md','两块板各自供电'));
detail.getRange('B38').values=[['板上排针位置引用工程现有接线文档；H2-14 等为排针位号，不是 MCU 封装脚号。']];
detail.getRange('B38:E38').format.font.italic=true;
detail.getRange('B38:E38').format.font.color='#607480';
detail.freezePanes.freezeRows(7);
for (const [start,end] of [[8,18],[23,26],[31,36]]) {
  for(let r=start;r<=end;r++) {
    if ((r-start)%2===1) detail.getRange(`B${r}:E${r}`).format.fill='#F5F8FA';
  }
}
wb.recalculate();
const check=await wb.inspect({kind:'table',range:'引脚对应表!B7:H11',include:'values,formulas',tableMaxRows:5,tableMaxCols:7,maxChars:2400});
console.log(check.ndjson);
const errors=await wb.inspect({kind:'match',searchTerm:'#REF!|#DIV/0!|#VALUE!|#NAME\\?|#N/A',options:{useRegex:true,maxResults:20},maxChars:1000});
console.log(errors.ndjson);
for (const [sheetName,range,previewName] of [['引脚对应表','B2:H45','pins.png'],['接口与接线说明','B2:E38','interfaces.png']]) {
  const blob=await wb.render({sheetName,range,scale:1.5,format:'png'});
  await fs.writeFile(path.join(out,previewName),new Uint8Array(await blob.arrayBuffer()));
}
const xlsx=await SpreadsheetFile.exportXlsx(wb);
await xlsx.save(path.join(out,filename));
await fs.writeFile(path.join(out,'expected.json'),JSON.stringify({filename,rows,interfaces,wiring,exceptions,pinCount:rows.length},null,2));
console.log(JSON.stringify({output:path.join(out,filename),pins:rows.length,sheets:2}));
