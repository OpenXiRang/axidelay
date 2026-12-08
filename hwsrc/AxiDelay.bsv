package AxiDelay;

import ConfigReg::*;
import RegIf::*;
import AxidelayRegs::*;

typedef struct {
  Bool burstStall;
  Bool stats;
} AxiDelayCfg;

typedef enum { Idle, ReqWait, FwdReq, RspWait, Respond } DelayState deriving (Bits, Eq);

interface AxiDelayIfc#(numeric type aw, numeric type dw, numeric type maxDelay, numeric type lfsrWidth);
  interface RegIf#(aw, dw)      regs;
  interface RegTarget#(32, 32)  up;
  interface RegManager#(32, 32) down;
endinterface

module mkAxiDelay#(AxiDelayCfg cfg)(AxiDelayIfc#(aw, dw, maxDelay, lfsrWidth))
    provisos (Mul#(TDiv#(dw, 8), 8, dw),
              Add#(_a, 8, aw),
              Add#(_b, 1, dw),
              Add#(_c, 2, dw),
              Add#(_d, 6, dw),
              Add#(_e, 8, dw),
              Add#(_f, 32, dw),
              Add#(_g, lfsrWidth, 32));

  AxidelayRegsIfc#(aw, dw, maxDelay, lfsrWidth) r <- mkAxidelayRegs(
      AxidelayRegsCfg { burstStall: cfg.burstStall, stats: cfg.stats });

  Reg#(DelayState)     st           <- mkConfigReg(Idle);
  Reg#(RegReq#(32,32)) q            <- mkReg(unpack(0));
  Reg#(RegRsp#(32))    rspBuf       <- mkReg(unpack(0));
  Reg#(Bit#(6))        waitCnt      <- mkReg(0);
  Reg#(Bit#(6))        latRspDly    <- mkReg(0);
  Reg#(Bool)           downInflight <- mkConfigReg(False);
  Reg#(Bool)           ansV         <- mkConfigReg(False);

  Reg#(Bit#(lfsrWidth)) lfsr       <- mkReg(truncate(32'h0000_ACE1));
  Reg#(Bool)            clrPend[2] <- mkCReg(2, False);
  Reg#(Bool)            seedPend[2]<- mkCReg(2, False);

  Reg#(Bit#(32)) statTxns   <- mkReg(0);
  Reg#(Bit#(32)) statStalls <- mkReg(0);

  Reg#(Bool)     bStalling  <- mkReg(True);
  Reg#(Bit#(8))  bCnt       <- mkReg(0);

  Wire#(Bool)            uV    <- mkDWire(False);
  Wire#(RegReq#(32, 32)) uQ    <- mkDWire(unpack(0));
  Wire#(Bool)            dRdy  <- mkDWire(False);
  Wire#(Bool)            dRspV <- mkDWire(False);
  Wire#(RegRsp#(32))     dRspX <- mkDWire(unpack(0));

  PulseWire incTxn   <- mkPulseWire;
  PulseWire incStall <- mkPulseWire;
  PulseWire stepPrng <- mkPulseWire;

  Integer maxDInt = valueOf(maxDelay);
  Integer lwInt   = valueOf(lfsrWidth);

  Bit#(8) maxD8 = fromInteger(maxDInt);
  Bit#(8) lw8   = fromInteger(lwInt);

  Bit#(32) lfsr32 = zeroExtend(lfsr);
  Bit#(32) poly32 = (lwInt == 8)  ? 32'h0000_00B8
                  : ((lwInt == 16) ? 32'h0000_B400
                                   : 32'h8020_0003);
  Bit#(lfsrWidth) lfsrMask = truncate(poly32);
  Bit#(lfsrWidth) shifted  = (lfsr[0] == 1) ? ((lfsr >> 1) ^ lfsrMask) : (lfsr >> 1);
  Bit#(lfsrWidth) nextLfsr = (shifted == 0) ? 1 : shifted;

  Bool active = (r.ctrl_en == 1) && (r.ctrl_mode != 0);
  Bool burstMode = cfg.burstStall && active && (r.ctrl_mode == 3);
  Bool burstBlocked = burstMode && bStalling && !downInflight;

  rule drive_ids;
    r.arch_id_in(32'h0800_0001);
    r.cap_in({ 14'b0, pack(cfg.stats), pack(cfg.burstStall), lw8, maxD8 });
    r.version_in(32'h0001_0000);
    r.stat_txns_in(cfg.stats ? statTxns : 0);
    r.stat_stall_cyc_in(cfg.stats ? statStalls : 0);
  endrule

  rule mark_ctrl;
    if (cfg.stats && r.ctrl_clr_stats_wr && r.ctrl_clr_stats_wr_val == 1)
      clrPend[1] <= True;
    if (r.seed_wr)
      seedPend[1] <= True;
  endrule

  rule prng_update;
    if (seedPend[0]) begin
      Bit#(lfsrWidth) sInit = truncate(r.seed);
      lfsr <= (sInit == 0) ? 1 : sInit;
      seedPend[0] <= False;
    end else if (stepPrng) begin
      lfsr <= nextLfsr;
    end
  endrule

  rule stats_update;
    if (!cfg.stats) begin
      clrPend[0] <= False;
    end else if (clrPend[0]) begin
      statTxns   <= 0;
      statStalls <= 0;
      clrPend[0] <= False;
    end else begin
      if (incTxn)   statTxns   <= statTxns + 1;
      if (incStall) statStalls <= statStalls + 1;
    end
  endrule

  rule burst_window;
    if (!burstMode) begin
      bStalling <= (r.burst_cfg_stall_len > 0);
      bCnt      <= 0;
    end else begin
      Bit#(8) effStall = r.burst_cfg_stall_len;
      Bit#(8) effPass  = (r.burst_cfg_pass_len == 0) ? 1 : r.burst_cfg_pass_len;
      if (bStalling) begin
        if (bCnt + 1 >= effStall) begin
          bStalling <= (effStall > 0 && effPass == 0);
          bCnt      <= 0;
        end else begin
          bCnt <= bCnt + 1;
        end
      end else begin
        if (bCnt + 1 >= effPass) begin
          bStalling <= (effStall > 0);
          bCnt      <= 0;
        end else begin
          bCnt <= bCnt + 1;
        end
      end
    end
  endrule

  rule accept (st == Idle && uV && !clrPend[0] && !seedPend[0]);
    Bit#(6) maxD = fromInteger(maxDInt);
    Bit#(6) capReq = (r.req_delay > maxD) ? maxD : r.req_delay;
    Bit#(6) capRsp = (r.rsp_delay > maxD) ? maxD : r.rsp_delay;

    Bit#(6) dReq = 0;
    Bit#(6) dRsp = 0;
    if (active && r.ctrl_mode == 1) begin
      dReq = capReq;
      dRsp = capRsp;
    end else if (active && r.ctrl_mode == 2) begin
      Bit#(6) rawA = lfsr32[5:0];
      Bit#(6) rawB = (lwInt == 8) ? lfsr32[7:2] : (lfsr32[11:6] ^ lfsr32[5:0]);
      Bit#(7) modReq = (capReq == 0) ? 0 : (zeroExtend(rawA) % (zeroExtend(capReq) + 7'd1));
      Bit#(7) modRsp = (capRsp == 0) ? 0 : (zeroExtend(rawB) % (zeroExtend(capRsp) + 7'd1));
      dReq = truncate(modReq);
      dRsp = truncate(modRsp);
      stepPrng.send();
    end

    q         <= uQ;
    latRspDly <= dRsp;
    if (dReq == 0) begin
      st <= FwdReq;
    end else begin
      waitCnt <= dReq;
      st      <= ReqWait;
    end
  endrule

  rule req_wait (st == ReqWait);
    incStall.send();
    if (waitCnt <= 1) st <= FwdReq;
    else waitCnt <= waitCnt - 1;
  endrule

  rule down_stall_cnt (st == FwdReq && burstBlocked);
    incStall.send();
  endrule

  rule down_ack (st == FwdReq && !burstBlocked && !downInflight && dRdy && !dRspV);
    downInflight <= True;
  endrule

  rule down_rsp (st == FwdReq && (!burstBlocked || downInflight) && dRspV);
    downInflight <= False;
    rspBuf       <= dRspX;
    if (latRspDly == 0) begin
      ansV <= True;
      st   <= Respond;
      incTxn.send();
    end else begin
      waitCnt <= latRspDly;
      st      <= RspWait;
    end
  endrule

  rule rsp_wait (st == RspWait);
    incStall.send();
    if (waitCnt <= 1) begin
      ansV <= True;
      st   <= Respond;
      incTxn.send();
    end else begin
      waitCnt <= waitCnt - 1;
    end
  endrule

  rule finish (st == Respond && ansV);
    ansV <= False;
    st   <= Idle;
  endrule

  interface regs = r.regs;

  interface RegTarget up;
    method Action req(Bool v, RegReq#(32, 32) x);
      uV._write(v);
      uQ._write(x);
    endmethod
    method Bool ready = (st == Idle) && !clrPend[0] && !seedPend[0];
    method Bool rspValid = ansV;
    method RegRsp#(32) rsp = rspBuf;
  endinterface

  interface RegManager down;
    method Bool valid = (st == FwdReq) && !downInflight && !burstBlocked;
    method RegReq#(32, 32) req = q;
    method Action ready(Bool v);
      dRdy._write(v);
    endmethod
    method Action resp(Bool v, RegRsp#(32) x);
      dRspV._write(v);
      dRspX._write(x);
    endmethod
  endinterface

endmodule

endpackage
