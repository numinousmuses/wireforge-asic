// RP2040js executes both actual PIO programs. The shell models external input
// synchronizers explicitly; the emulator exposes raw GPIO input values.
const fs=require('node:fs'), assert=require('node:assert/strict');
const {RP2040}=require(process.env.RP2040JS || './package');
const corpus=name=>fs.readFileSync(name+'.hex','utf8').trim().split(/\s+/).map(x=>parseInt(x,16));
const tx=corpus('tx'), rx=corpus('rx');
function run(half,phasePs,bypass=false,stall=0,pack=1,offset=0,period=512,fifoWords=4){
 const rp=new RP2040(), p=rp.pio[0], [spi,trig]=p.machines;
 // Sensitivity model only. Eight words on BOTH sides of ONE SM is
 // impossible on RP2040; this gives a hypothetical dual-SM FIFO pairing
 // zero coordination cost. Normal benchmark rows always use four.
 if(fifoWords!==4){
   const FIFO=spi.txFIFO.constructor;
   spi.txFIFO=new FIFO(fifoWords);spi.rxFIFO=new FIFO(fifoWords);
 }
 for(const pin of [2,3])rp.gpio[pin].padValue|=0x40;
 // OUT PINS,1 SIDE 0; IN PINS,1 SIDE 1. Delays scale the half-period.
 p.instructions[0]=0x6001|((half-1)<<8);
 p.instructions[1]=0x5001|((half-1)<<8);
 p.instructions[2]=0xa000; // MOV PINS,PINS (input base trigger, one-bit output ACK)
 spi.execCtrl=1<<12;spi.pinCtrl=(1<<29)|(1<<20)|(2<<15)|1;
 spi.shiftCtrl=(1<<16)|(1<<17)|((8*pack%32)<<20)|((8*pack%32)<<25);
 trig.pc=2;trig.execCtrl=(2<<12)|(2<<7);trig.pinCtrl=(1<<20)|(3<<15)|4;
 p.pinDirectionsChanged(3,0,2);p.pinDirectionsChanged(1,4,1);
 spi.outputShiftCount=32; // empty OSR after initialization
 let prevMosi=0,lastToggle=-100;
 let fed=0,read=0,bits=0,next=0,priorClock=0,first,last;
 let miso=rx[0]>>7,pendingAt=Infinity,pendingValue=0;
 let raw=0,s1=0,s2=0,origin=0,probes=0,acks=0,priorAck=0,worst=0;
 for(let cycle=0;cycle<2000000;cycle++){
   const wtime=cycle+offset;
   const supply=!stall || (stall>=2?wtime%period<128:wtime%97<48);
   const drain=stall===3?(wtime+period/2)%period<128:!stall || (stall===2?wtime%period<128:wtime%131<41);
   if(supply && !spi.txFIFO.full && fed<tx.length){
     let w=0;for(let k=0;k<pack;k++)w|=tx[fed++]<<(24-8*k);
     const waiting=spi.waiting;spi.writeFIFO(w);
     if(waiting && !spi.waiting)next=Math.max(next,cycle+half);
   }
   // At this edge, the peripheral's 4ns clock-to-out delay since the
   // falling edge has already expired. Initialize bit 7 before first SCLK.
   if(cycle*16666>=pendingAt){miso=pendingValue;pendingAt=Infinity;}
   rp.gpio[2].setInputValue(!!miso);
   rp.gpio[3].setInputValue(!!(bypass?raw:s2));
   trig.step();
   if(cycle===next){const before=spi.cycles;spi.step();next+=Math.max(1,spi.cycles-before);}
   const clock=p.pinValues&1, ack=(p.pinValues>>4)&1;
   if(priorClock && !clock){pendingValue=(rx[bits>>3]>>(7-bits%8))&1;pendingAt=cycle*16666+4000;}
   if(clock!==priorClock){assert(cycle-lastToggle>=half);lastToggle=cycle;}
   if(!priorClock && clock){
     assert.equal(prevMosi,(p.pinValues>>1)&1,"MOSI setup at sampling edge");
     assert.equal((p.pinValues>>1)&1,(tx[bits>>3]>>(7-bits%8))&1);
     if(bits===0)first=cycle;if(bits===8*(tx.length-1))last=cycle;bits++;
   }
   if(!priorAck && ack){acks++;worst=Math.max(worst,cycle-origin);}
   priorAck=ack;priorClock=clock;prevMosi=(p.pinValues>>1)&1;
   s2=s1;s1=raw;
   // Change raw trigger after this edge; phasePs selects the sub-cycle offset.
   if(bits>0 && bits<8*tx.length-32 && cycle%53===0){raw=1;origin=cycle;probes++;}
   if(cycle-origin===5)raw=0;
   if(drain && !spi.rxFIFO.empty){
     const waiting=spi.waiting;const w=spi.readFIFO();if(waiting && !spi.waiting)next=Math.max(next,cycle+half);for(let k=0;k<pack;k++)assert.equal((w>>>(8*(pack-1-k)))&255,rx[read++]);
   }
   if(read===tx.length){
     assert.equal(bits,8*tx.length);assert.equal(acks,probes);
     assert.equal(worst,bypass?1:3);
     return {half,phasePs,period,offset,fifoWords,totalCycles:cycle+1,pack,stall,bypass,bytes:read,span:last-first,probes,acks,worst};
   }
 }
 throw Error('timeout');
}
// Same service schedules as the WireForge 60 MHz rows in run_benchmarks.py:
// stall 0 = continuous, 2 = simultaneous 768-clk pause per 896, 3 = staggered by 448.
// fifoWords=4 is the real RP2040 (4 x 32-bit = 16 B per direction).
// fifoWords=32 is a hypothetical 128 B-per-direction parity model, used only to
// show that the gap comes from buffer depth.
const row=(stall,fifoWords)=>{
  const r=run(1,1,false,stall,4,0,896,fifoWords);
  r.bytes_per_second_each=Math.round(r.bytes*60000000/r.totalCycles);
  return r;
};
console.log(JSON.stringify({
  fifo16:[3,0,2].map(stall=>row(stall,4)),
  parity128:[3,0,2].map(stall=>row(stall,32)),
},null,2));
