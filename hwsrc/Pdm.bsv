package Pdm;

import RegIf::*;
import PdmRegs::*;

typedef struct {
  String order;
  Bool   hpf;
} PdmCfg;

interface PdmPins;
  (* always_ready, result = "pdm_clk" *) method Bit#(1) pdm_clk;
  (* always_ready, always_enabled, prefix = "" *)
  method Action pdm_in((* port = "pdm_d" *) Bit#(1) pdm_d);
endinterface

interface PdmIfc#(numeric type aw, numeric type dw, numeric type osr, numeric type channels);
  interface RegIf#(aw, dw) regs;
  interface PdmPins        pdm;
  (* always_ready *) method Bool irq;
endinterface

module mkPdm#(PdmCfg cfg)(PdmIfc#(aw, dw, osr, channels))
    provisos (Mul#(TDiv#(dw, 8), 8, dw), Add#(_a, 8, aw),
              Add#(_b, 1, dw), Add#(_c, 16, dw), Add#(_d, 32, dw));

  PdmRegsIfc#(aw, dw) r <- mkPdmRegs;

  Bool isCic3   = (cfg.order == "cic3");
  Bool hasRight = (valueOf(channels) == 2);

  Reg#(Bit#(16)) divCnt  <- mkReg(0);
  Reg#(Bit#(1))  clkR    <- mkReg(0);
  Reg#(Bit#(8))  osrCnt  <- mkReg(0);
  Reg#(Bit#(8))  rOsrCnt <- mkReg(0);

  Reg#(Int#(32)) li1 <- mkReg(0);
  Reg#(Int#(32)) li2 <- mkReg(0);
  Reg#(Int#(32)) li3 <- mkReg(0);
  Reg#(Int#(32)) ld1 <- mkReg(0);
  Reg#(Int#(32)) ld2 <- mkReg(0);
  Reg#(Int#(32)) ld3 <- mkReg(0);
  Reg#(Int#(32)) lpx <- mkReg(0);
  Reg#(Int#(32)) lpy <- mkReg(0);

  Reg#(Int#(32)) ri1 <- mkReg(0);
  Reg#(Int#(32)) ri2 <- mkReg(0);
  Reg#(Int#(32)) ri3 <- mkReg(0);
  Reg#(Int#(32)) rd1 <- mkReg(0);
  Reg#(Int#(32)) rd2 <- mkReg(0);
  Reg#(Int#(32)) rd3 <- mkReg(0);
  Reg#(Int#(32)) rpx <- mkReg(0);
  Reg#(Int#(32)) rpy <- mkReg(0);

  Reg#(Bit#(32)) pcmLR  <- mkReg(0);
  Reg#(Bit#(32)) pcmRR  <- mkReg(0);
  Reg#(Bool)     validR <- mkReg(False);
  Reg#(Bool)     rdyEv  <- mkReg(False);

  Reg#(Bool)     clrPend[2] <- mkCReg(2, False);
  Reg#(Bool)     injPend[2] <- mkCReg(2, False);
  Wire#(Bit#(1)) pdmDin     <- mkBypassWire;

  rule mark;
    if (r.ctrl_clr_wr     && r.ctrl_clr_wr_val     == 1) clrPend[1] <= True;
    if (r.irq_set_wr      && r.irq_set_wr_val      == 1) injPend[1] <= True;
  endrule

  rule show;
    r.pcm_l_in(pcmLR);
    r.pcm_r_in(pcmRR);
    r.sts_valid_in(pack(validR));
    if (rdyEv || injPend[0]) r.sts_ready_set(1);
    if (rdyEv && r.sts_ready == 1) r.sts_ovf_set(1);
    r.arch_id_in(32'h0500_0002);
    r.cap_in({29'b0, pack(cfg.hpf), pack(isCic3), pack(hasRight)});
    r.version_in(32'h0001_0000);
  endrule

  rule step;
    Bool nRdy = False;

    if (r.ctrl_en == 0 || clrPend[0]) begin
      divCnt  <= 0;
      clkR    <= 0;
      osrCnt  <= 0;
      rOsrCnt <= 0;
      li1 <= 0; li2 <= 0; li3 <= 0; ld1 <= 0; ld2 <= 0; ld3 <= 0; lpx <= 0; lpy <= 0;
      ri1 <= 0; ri2 <= 0; ri3 <= 0; rd1 <= 0; rd2 <= 0; rd3 <= 0; rpx <= 0; rpy <= 0;
      validR <= False;
      if (clrPend[0]) begin
        pcmLR <= 0;
        pcmRR <= 0;
      end
    end else if (divCnt < r.div) begin
      divCnt <= divCnt + 1;
    end else begin
      divCnt <= 0;
      Bit#(1) nclk = ~clkR;
      clkR <= nclk;
      Int#(32) samp = (pdmDin == 1) ? 1 : -1;

      if (nclk == 1) begin
        Int#(32) ni1 = li1 + samp;
        Int#(32) ni2 = li2 + ni1;
        Int#(32) ni3 = li3 + ni2;
        li1 <= ni1; li2 <= ni2; li3 <= ni3;
        if (osrCnt >= fromInteger(valueOf(osr) - 1)) begin
          osrCnt <= 0;
          Int#(32) tap = isCic3 ? ni3 : ni2;
          Int#(32) c1  = tap - ld1; ld1 <= tap;
          Int#(32) c2  = c1  - ld2; ld2 <= c1;
          Int#(32) c3  = c2  - ld3; ld3 <= c2;
          Int#(32) cic = isCic3 ? c3 : c2;
          Int#(32) hp  = cic - lpx + lpy - (lpy >> 3);
          lpx <= cic;
          lpy <= hp;
          pcmLR  <= pack((cfg.hpf && r.ctrl_hpf_en == 1) ? hp : cic);
          validR <= True;
          nRdy   = True;
        end else begin
          osrCnt <= osrCnt + 1;
        end
      end else if (hasRight && r.ctrl_stereo == 1) begin
        Int#(32) ni1 = ri1 + samp;
        Int#(32) ni2 = ri2 + ni1;
        Int#(32) ni3 = ri3 + ni2;
        ri1 <= ni1; ri2 <= ni2; ri3 <= ni3;
        if (rOsrCnt >= fromInteger(valueOf(osr) - 1)) begin
          rOsrCnt <= 0;
          Int#(32) tap = isCic3 ? ni3 : ni2;
          Int#(32) c1  = tap - rd1; rd1 <= tap;
          Int#(32) c2  = c1  - rd2; rd2 <= c1;
          Int#(32) c3  = c2  - rd3; rd3 <= c2;
          Int#(32) cic = isCic3 ? c3 : c2;
          Int#(32) hp  = cic - rpx + rpy - (rpy >> 3);
          rpx <= cic;
          rpy <= hp;
          pcmRR <= pack((cfg.hpf && r.ctrl_hpf_en == 1) ? hp : cic);
        end else begin
          rOsrCnt <= rOsrCnt + 1;
        end
      end
    end

    rdyEv      <= nRdy;
    clrPend[0] <= False;
    injPend[0] <= False;
  endrule

  interface regs = r.regs;

  interface PdmPins pdm;
    method Bit#(1) pdm_clk = clkR;
    method Action pdm_in(Bit#(1) pdm_d);
      pdmDin <= pdm_d;
    endmethod
  endinterface

  method Bool irq = (r.ctrl_irq_en == 1) && ((r.sts_ready == 1) || (r.sts_ovf == 1));
endmodule

endpackage
