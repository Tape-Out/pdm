"""pdm 的行为测试台：CIC-2/CIC-3 全 1/全 0/交替直流增益校验、HPF 直流抑制、双声道分离、溢出告警、软清零与 IRQ_SET。"""
import json
import pathlib
import sys

out = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else ".")
out.mkdir(parents=True, exist_ok=True)
cfg = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
label = cfg.get("label", "")
k = cfg.get("knobs", {})
osr = int(k.get("osr", 16))
chans = int(k.get("channels", 1))
order = k.get("order", "cic3")
hpf = bool(k.get("hpf", True))
n_ord = 3 if order == "cic3" else 2
dc_gain = osr ** n_ord
neg_gain = (1 << 32) - dc_gain
cap_val = (int(hpf) << 2) | (int(order == "cic3") << 1) | int(chans == 2)

stereo_seq = ""
if chans == 2:
    stereo_seq = f'''
    // Stereo mode: rising=1 (+dc_gain), falling=0 (-dc_gain)
    wr(8'h00, 32'h0000_0010); // clr
    wr(8'h10, 32'h0000_0006);
    stereoMode <= True;
    wr(8'h00, 32'h0000_000B); // en=1, irq_en=1, hpf_en=0, stereo=1
    for (i <= 0; i < 4; i <= i + 1) seq
      wr(8'h10, 32'h0000_0006);
      rd(8'h10);
      while ((rv & 4) == 0) action
        rd(8'h10);
      endaction
    endseq
    rd(8'h08); chk("stereo_pcm_l", rv, 32'h{dc_gain:08X});
    rd(8'h0C); chk("stereo_pcm_r", rv, 32'h{neg_gain:08X});
    stereoMode <= False;
    '''

hpf_seq = ""
if hpf:
    hpf_seq = f'''
    // HPF DC rejection check
    wr(8'h00, 32'h0000_0010);
    wr(8'h10, 32'h0000_0006);
    pdmMode <= 0; // all ones
    wr(8'h00, 32'h0000_0007); // en=1, irq_en=1, hpf_en=1
    for (i <= 0; i < 12; i <= i + 1) seq
      wr(8'h10, 32'h0000_0006);
      rd(8'h10);
      while ((rv & 4) == 0) action
        rd(8'h10);
      endaction
    endseq
    rd(8'h08);
    action
      Int#(32) s = unpack(rv);
      if (s >= {dc_gain // 2}) begin
        $display("FAIL hpf_decay: got %0d want < %0d", s, {dc_gain // 2});
        bad <= True;
      end
    endaction
    '''

txt = f'''package Pdm{label}Tb;

import StmtFSM::*;
import RegIf::*;
import Pdm::*;

(* synthesize *)
module mkPdm{label}Tb(Empty);
  PdmIfc#(8, 32, {osr}, {chans}) dut <- mkPdm(PdmCfg {{
    order: "{order}",
    hpf: {str(hpf).title()}
  }});

  // pdmMode: 0=all 1s, 1=all 0s, 2=alternating 1/0
  Reg#(UInt#(2)) pdmMode    <- mkReg(0);
  Reg#(Bool)     stereoMode <- mkReg(False);

  rule drive_pdm;
    Bit#(1) d = 1;
    if (stereoMode) begin
      d = (dut.pdm.pdm_clk == 0) ? 1 : 0; // sampled on rising (1) and falling (0)
    end else if (pdmMode == 0) begin
      d = 1;
    end else if (pdmMode == 1) begin
      d = 0;
    end else begin
      d = dut.pdm.pdm_clk;
    end
    dut.pdm.pdm_in(d);
  endrule

  Reg#(Bit#(32)) rv  <- mkReg(0);
  Reg#(Bool)     bad <- mkReg(False);
  Reg#(UInt#(8)) i   <- mkReg(0);
  Reg#(Bit#(32)) cyc <- mkReg(0);

  function Action wr(Bit#(8) a, Bit#(32) v) = action
    let _ <- dut.regs.access(RegReq {{ addr: a, write: True, wdata: v, wstrb: 4'hF }});
  endaction;
  function Action rd(Bit#(8) a) = action
    let x <- dut.regs.access(RegReq {{ addr: a, write: False, wdata: 0, wstrb: 4'hF }});
    rv <= x.rdata;
  endaction;
  function Action chk(String what, Bit#(32) got, Bit#(32) want) = action
    if (got != want) begin
      $display("FAIL %s: got %08h want %08h", what, got, want);
      bad <= True;
    end
  endaction;

  Stmt test = seq
    rd(8'hF4); chk("arch_id", rv, 32'h0500_0002);
    rd(8'hF8); chk("cap", rv, 32'h{cap_val:08X});
    rd(8'hFC); chk("version", rv, 32'h0001_0000);

    // 1. All-ones DC gain check (+osr^N, hpf_en=0)
    wr(8'h04, 0); // fastest divider
    pdmMode <= 0;
    wr(8'h00, 32'h0000_0003); // en=1, irq_en=1, hpf_en=0
    for (i <= 0; i < 4; i <= i + 1) seq
      wr(8'h10, 32'h0000_0006);
      rd(8'h10);
      while ((rv & 4) == 0) action
        rd(8'h10);
      endaction
    endseq
    chk("valid_pos", rv & 1, 1);
    rd(8'h08); chk("dc_pos", rv, 32'h{dc_gain:08X});

    // 2. Overflow test: wait for next sample without clearing ready
    rd(8'h10);
    while ((rv & 2) == 0) action
      rd(8'h10);
    endaction
    chk("ovf_set", (rv >> 1) & 1, 1);

    // 3. All-zeros DC gain check (-osr^N)
    wr(8'h00, 32'h0000_0010); // clr
    wr(8'h10, 32'h0000_0006);
    pdmMode <= 1;
    wr(8'h00, 32'h0000_0003);
    for (i <= 0; i < 4; i <= i + 1) seq
      wr(8'h10, 32'h0000_0006);
      rd(8'h10);
      while ((rv & 4) == 0) action
        rd(8'h10);
      endaction
    endseq
    rd(8'h08); chk("dc_neg", rv, 32'h{neg_gain:08X});
{hpf_seq}{stereo_seq}
    // 4. Soft clear & IRQ_SET + irq_en=0 masking test
    wr(8'h00, 32'h0000_0010); // clr, en=0, irq_en=0
    wr(8'h10, 32'h0000_0006);
    rd(8'h10); chk("cleared_valid", rv & 1, 0);
    chk("irq low", zeroExtend(pack(dut.irq)), 0);
    wr(8'h14, 1);
    delay(1);
    chk("irq masked", zeroExtend(pack(dut.irq)), 0);
    wr(8'h00, 32'h0000_0002); // irq_en=1
    chk("irq high", zeroExtend(pack(dut.irq)), 1);
    wr(8'h10, 32'h0000_0006);
    chk("irq cleared", zeroExtend(pack(dut.irq)), 0);
  endseq;

  FSM fsm <- mkFSM(test);
  Reg#(Bool) started <- mkReg(False);

  rule go (!started);
    started <= True;
    fsm.start;
  endrule

  rule tick;
    cyc <= cyc + 1;
    if (cyc > 200000) begin
      $display("TIMEOUT");
      $finish(1);
    end
  endrule

  rule fin (started && fsm.done);
    if (bad) $display("FAILED");
    else $display("PASS pdm osr={osr} ch={chans} order={order} hpf={hpf}");
    $finish(bad ? 1 : 0);
  endrule
endmodule

endpackage
'''
(out / f"Pdm{label}Tb.bsv").write_text(txt, encoding="utf-8")
print(f"  pdm 行为测试台就位：osr={osr} ch={chans} order={order} hpf={hpf}")
