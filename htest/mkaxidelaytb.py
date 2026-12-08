"""axidelay behavior testbench: verifies bypass, fixed delay, LFSR determinism, burst-stall, stats, and IDs."""
import json
import pathlib
import sys

out = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
out.mkdir(parents=True, exist_ok=True)
cfg = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
label = cfg.get("label", "")
k = cfg.get("knobs") or {}
max_delay = int(k.get("maxDelay", 15))
lfsr_width = int(k.get("lfsrWidth", 16))
burst_stall = bool(k.get("burstStall", False))
stats_en = bool(k.get("stats", True))

cap_val = ((1 if stats_en else 0) << 17) | ((1 if burst_stall else 0) << 16) | (lfsr_width << 8) | (max_delay & 0xFF)
req_fix = min(3, max_delay)
rsp_fix = min(2, max_delay)
req_rnd = min(5, max_delay)
rsp_rnd = min(4, max_delay)

txt = f'''package AxiDelay{label}Tb;

import ConfigReg::*;
import RegFile::*;
import RegIf::*;
import AxiDelay::*;

typedef enum {{
  IdArch, IdCap, IdVer,
  BypPre, BypW, BypR, BypChk,
  EnBypCfg, EnBypW, EnBypR, EnBypChk,
  FixCfg, FixClearW, FixW, FixR, FixChkStat,
  LfsrCfgA, LfsrRunA, LfsrSaveA,
  LfsrCfgB, LfsrRunB, LfsrChkB,
  BurstCfg, BurstRun, BurstChk,
  Done
}} Phase deriving (Bits, Eq);

(* synthesize *)
module mkAxiDelay{label}Tb(Empty);
  AxiDelayIfc#(8, 32, {max_delay}, {lfsr_width}) d <- mkAxiDelay(AxiDelayCfg {{
    burstStall: {str(burst_stall).title()},
    stats: {str(stats_en).title()}
  }});

  RegFile#(Bit#(6), Bit#(32)) ram <- mkRegFileFull();
  Reg#(Phase)    ph        <- mkReg(IdArch);
  Reg#(Bit#(8))  s         <- mkReg(0);
  Reg#(Bit#(32)) cyc       <- mkConfigReg(0);
  Reg#(Bool)     bad       <- mkReg(False);

  Reg#(Bool)     inflight  <- mkReg(False);
  Reg#(Bit#(32)) txnStart  <- mkReg(0);
  Reg#(Bit#(32)) txnLat    <- mkReg(0);
  Reg#(Bit#(32)) baseLat   <- mkReg(0);
  Reg#(Bit#(32)) lfsrStA   <- mkReg(0);
  Reg#(Bit#(8))  iter      <- mkReg(0);
  Reg#(Bit#(1))  isRead    <- mkReg(0);
  Reg#(Bit#(32)) curAddr   <- mkReg(0);
  Reg#(Bit#(32)) curWdata  <- mkReg(0);
  Reg#(Bool)     curWrite  <- mkReg(False);
  Reg#(Bit#(32)) gotData   <- mkReg(0);

  rule tick;
    cyc <= cyc + 1;
    if (cyc > 20000) begin
      $display("TIMEOUT in phase %0d s=%0d", pack(ph), s);
      $finish(1);
    end
  endrule

  // Behavioral 0-cycle RAM responder on down interface
  rule ram_serve;
    let req = d.down.req;
    Bit#(6) idx = truncate(req.addr >> 2);
    Bit#(32) old = ram.sub(idx);
    if (d.down.valid && req.write) begin
      ram.upd(idx, applyStrb(old, req.wdata, req.wstrb));
    end
    d.down.ready(d.down.valid);
    d.down.resp(d.down.valid, RegRsp {{ rdata: old, err: False }});
  endrule

  function Action wrReg(Bit#(8) a, Bit#(32) v) = action
    let _ <- d.regs.access(RegReq {{ addr: a, write: True, wdata: v, wstrb: 4'hF }});
  endaction;

  function ActionValue#(Bit#(32)) rdReg(Bit#(8) a) = actionvalue
    let x <- d.regs.access(RegReq {{ addr: a, write: False, wdata: 0, wstrb: 4'hF }});
    return x.rdata;
  endactionvalue;

  // Helper rules for single-txn up traffic when s == 10 (issue) / s == 11 (wait)
  rule drive_up_req (s == 10);
    Bool send = !inflight;
    d.up.req(send, RegReq {{ addr: curAddr, write: curWrite, wdata: curWdata, wstrb: 4'hF }});
    if (send && d.up.ready) begin
      inflight <= True;
      txnStart <= cyc;
      s        <= 11;
    end
  endrule

  rule wait_up_rsp (s == 11 && d.up.rspValid);
    inflight <= False;
    txnLat   <= cyc - txnStart;
    if (d.up.rsp.err) begin
      $display("FAIL unexpected upstream bus error at addr %08h", curAddr);
      bad <= True;
    end
    gotData <= d.up.rsp.rdata;
    s       <= 12;
  endrule

  rule idArch (ph == IdArch);
    let x <- rdReg(8'hF4);
    if (x != 32'h0800_0001) begin $display("FAIL arch_id %08h", x); bad <= True; end
    ph <= IdCap;
  endrule

  rule idCap (ph == IdCap);
    let x <- rdReg(8'hF8);
    if (x != 32'h{cap_val:08X}) begin $display("FAIL cap %08h want {cap_val:08X}", x); bad <= True; end
    ph <= IdVer;
  endrule

  rule idVer (ph == IdVer);
    let x <- rdReg(8'hFC);
    if (x != 32'h0001_0000) begin $display("FAIL version %08h", x); bad <= True; end
    ph <= BypPre; s <= 0;
  endrule

  // Bypass with en=0 despite non-zero delay registers
  rule bypPre (ph == BypPre);
    case (s)
      0: wrReg(8'h04, 32'd{req_fix});
      1: wrReg(8'h08, 32'd{rsp_fix});
      2: wrReg(8'h00, 32'h0000_0008); // en=0, mode=0, clr_stats=1
      default: begin ph <= BypW; s <= 0; end
    endcase
    if (s < 3) s <= s + 1;
  endrule

  rule bypW (ph == BypW && s != 10 && s != 11);
    if (s == 0) begin
      curAddr <= 32'h0000_0010; curWrite <= True; curWdata <= 32'hCAFE_0001; s <= 10;
    end else if (s == 12) begin
      baseLat <= txnLat;
      ph <= BypR; s <= 0;
    end
  endrule

  rule bypR (ph == BypR && s != 10 && s != 11);
    if (s == 0) begin
      curAddr <= 32'h0000_0010; curWrite <= False; curWdata <= 0; s <= 10;
    end else if (s == 12) begin
      Bool wrong = False;
      if (gotData != 32'hCAFE_0001) begin
        $display("FAIL bypass read %08h want CAFE0001", gotData); wrong = True;
      end
      if (txnLat != baseLat) begin
        $display("FAIL bypass latency mismatch %0d vs %0d", txnLat, baseLat); wrong = True;
      end
      if (wrong) bad <= True;
      ph <= BypChk; s <= 0;
    end
  endrule

  rule bypChk (ph == BypChk);
    if (s == 0) begin
      let tx <- rdReg(8'h14);
      let st <- rdReg(8'h18);
      Bool wrong = False;
      if ({str(stats_en).title()} && (tx != 2 || st != 0)) begin
        $display("FAIL bypass stats tx=%0d stall=%0d want 2/0", tx, st); wrong = True;
      end
      if (!{str(stats_en).title()} && (tx != 0 || st != 0)) begin
        $display("FAIL stats disabled yet nonzero %0d/%0d", tx, st); wrong = True;
      end
      if (wrong) bad <= True;
      s <= 1;
    end else begin
      ph <= EnBypCfg; s <= 0;
    end
  endrule

  // Bypass with en=1, mode=0
  rule enBypCfg (ph == EnBypCfg);
    wrReg(8'h00, 32'h0000_0004); // en=1, mode=0
    ph <= EnBypW; s <= 0;
  endrule

  rule enBypW (ph == EnBypW && s != 10 && s != 11);
    if (s == 0) begin
      curAddr <= 32'h0000_0014; curWrite <= True; curWdata <= 32'hFACE_1234; s <= 10;
    end else if (s == 12) begin
      ph <= EnBypR; s <= 0;
    end
  endrule

  rule enBypR (ph == EnBypR && s != 10 && s != 11);
    if (s == 0) begin
      curAddr <= 32'h0000_0014; curWrite <= False; curWdata <= 0; s <= 10;
    end else if (s == 12) begin
      if (gotData != 32'hFACE_1234) begin $display("FAIL en-bypass %08h", gotData); bad <= True; end
      ph <= EnBypChk; s <= 0;
    end
  endrule

  rule enBypChk (ph == EnBypChk);
    let st <- rdReg(8'h18);
    if (st != 0) begin $display("FAIL mode=0 en=1 stalled %0d", st); bad <= True; end
    ph <= FixCfg; s <= 0;
  endrule

  // Fixed delay mode=1, en=1: exact req_fix + rsp_fix added cycles per txn
  rule fixCfg (ph == FixCfg);
    case (s)
      0: wrReg(8'h04, 32'd{req_fix});
      1: wrReg(8'h08, 32'd{rsp_fix});
      2: wrReg(8'h00, 32'h0000_000D); // clr_stats=1, en=1, mode=1
      default: begin ph <= FixW; s <= 0; end
    endcase
    if (s < 3) s <= s + 1;
  endrule

  rule fixW (ph == FixW && s != 10 && s != 11);
    if (s == 0) begin
      curAddr <= 32'h0000_0020; curWrite <= True; curWdata <= 32'h1122_3344; s <= 10;
    end else if (s == 12) begin
      if (txnLat != baseLat + {req_fix + rsp_fix}) begin
        $display("FAIL fixed write lat=%0d want %0d", txnLat, baseLat + {req_fix + rsp_fix});
        bad <= True;
      end
      ph <= FixR; s <= 0;
    end
  endrule

  rule fixR (ph == FixR && s != 10 && s != 11);
    if (s == 0) begin
      curAddr <= 32'h0000_0020; curWrite <= False; curWdata <= 0; s <= 10;
    end else if (s == 12) begin
      Bool wrong = False;
      if (gotData != 32'h1122_3344) begin $display("FAIL fixed read %08h", gotData); wrong = True; end
      if (txnLat != baseLat + {req_fix + rsp_fix}) begin
        $display("FAIL fixed read lat=%0d want %0d", txnLat, baseLat + {req_fix + rsp_fix});
        wrong = True;
      end
      if (wrong) bad <= True;
      ph <= FixChkStat; s <= 0;
    end
  endrule

  rule fixChkStat (ph == FixChkStat);
    let tx <- rdReg(8'h14);
    let st <- rdReg(8'h18);
    if ({str(stats_en).title()}) begin
      if (tx != 2 || st != {2 * (req_fix + rsp_fix)}) begin
        $display("FAIL fixed stats tx=%0d stall=%0d want 2/%0d", tx, st, {2 * (req_fix + rsp_fix)});
        bad <= True;
      end
    end
    ph <= LfsrCfgA; s <= 0; iter <= 0; isRead <= 0;
  endrule

  // LFSR mode=2 run A
  rule lfsrCfgA (ph == LfsrCfgA);
    case (s)
      0: wrReg(8'h04, 32'd{req_rnd});
      1: wrReg(8'h08, 32'd{rsp_rnd});
      2: wrReg(8'h0C, 32'h1234_5678);
      3: wrReg(8'h00, 32'h0000_000E); // clr_stats=1, en=1, mode=2
      default: begin ph <= LfsrRunA; s <= 0; iter <= 0; isRead <= 0; end
    endcase
    if (s < 4) s <= s + 1;
  endrule

  rule lfsrRunA (ph == LfsrRunA && s != 10 && s != 11);
    if (s == 0) begin
      curAddr  <= 32'h0000_0040 + (zeroExtend(iter) << 2);
      curWrite <= (isRead == 0);
      curWdata <= 32'hA500_0000 | zeroExtend(iter);
      s <= 10;
    end else if (s == 12) begin
      if (isRead == 1 && gotData != (32'hA500_0000 | zeroExtend(iter))) begin
        $display("FAIL lfsrA iter=%0d got %08h", iter, gotData); bad <= True;
      end
      if (isRead == 0) begin
        isRead <= 1; s <= 0;
      end else if (iter < 3) begin
        iter <= iter + 1; isRead <= 0; s <= 0;
      end else begin
        ph <= LfsrSaveA; s <= 0;
      end
    end
  endrule

  rule lfsrSaveA (ph == LfsrSaveA);
    let st <- rdReg(8'h18);
    lfsrStA <= st;
    if ({str(stats_en).title()} && st == 0) begin
      $display("FAIL lfsrA recorded 0 stall cycles"); bad <= True;
    end
    ph <= LfsrCfgB; s <= 0; iter <= 0; isRead <= 0;
  endrule

  // Re-seed identically -> verify exact deterministic stall cycles
  rule lfsrCfgB (ph == LfsrCfgB);
    case (s)
      0: wrReg(8'h0C, 32'h1234_5678);
      1: wrReg(8'h00, 32'h0000_000E); // clr_stats=1, en=1, mode=2
      default: begin ph <= LfsrRunB; s <= 0; iter <= 0; isRead <= 0; end
    endcase
    if (s < 2) s <= s + 1;
  endrule

  rule lfsrRunB (ph == LfsrRunB && s != 10 && s != 11);
    if (s == 0) begin
      curAddr  <= 32'h0000_0060 + (zeroExtend(iter) << 2);
      curWrite <= (isRead == 0);
      curWdata <= 32'h5A00_0000 | zeroExtend(iter);
      s <= 10;
    end else if (s == 12) begin
      if (isRead == 1 && gotData != (32'h5A00_0000 | zeroExtend(iter))) begin
        $display("FAIL lfsrB iter=%0d got %08h", iter, gotData); bad <= True;
      end
      if (isRead == 0) begin
        isRead <= 1; s <= 0;
      end else if (iter < 3) begin
        iter <= iter + 1; isRead <= 0; s <= 0;
      end else begin
        ph <= LfsrChkB; s <= 0;
      end
    end
  endrule

  rule lfsrChkB (ph == LfsrChkB);
    let st <- rdReg(8'h18);
    if (st != lfsrStA) begin
      $display("FAIL lfsr determinism %0d vs %0d", st, lfsrStA); bad <= True;
    end
    ph <= {"BurstCfg" if burst_stall else "Done"};
    s <= 0; iter <= 0; isRead <= 0;
  endrule

  rule burstCfg (ph == BurstCfg);
    case (s)
      0: wrReg(8'h10, 32'h0000_0204); // pass_len=2, stall_len=4
      1: wrReg(8'h00, 32'h0000_000F); // clr_stats=1, en=1, mode=3
      default: begin ph <= BurstRun; s <= 0; iter <= 0; isRead <= 0; end
    endcase
    if (s < 2) s <= s + 1;
  endrule

  rule burstRun (ph == BurstRun && s != 10 && s != 11);
    if (s == 0) begin
      curAddr  <= 32'h0000_0080 + (zeroExtend(iter) << 2);
      curWrite <= (isRead == 0);
      curWdata <= 32'hB000_0000 | zeroExtend(iter);
      s <= 10;
    end else if (s == 12) begin
      if (isRead == 1 && gotData != (32'hB000_0000 | zeroExtend(iter))) begin
        $display("FAIL burst iter=%0d got %08h", iter, gotData); bad <= True;
      end
      if (isRead == 0) begin
        isRead <= 1; s <= 0;
      end else if (iter < 3) begin
        iter <= iter + 1; isRead <= 0; s <= 0;
      end else begin
        ph <= BurstChk; s <= 0;
      end
    end
  endrule

  rule burstChk (ph == BurstChk);
    let st <- rdReg(8'h18);
    if ({str(stats_en).title()} && st == 0) begin
      $display("FAIL burst-stall recorded 0 stall cycles"); bad <= True;
    end
    ph <= Done;
  endrule

  rule fin (ph == Done);
    if (bad) begin
      $display("FAILED");
      $finish(1);
    end else begin
      $display("PASS axidelay (maxDelay={max_delay} lfsrWidth={lfsr_width} burstStall={burst_stall} stats={stats_en})");
      $finish(0);
    end
  endrule

endmodule

endpackage
'''

(out / f"AxiDelay{label}Tb.bsv").write_text(txt, encoding="utf-8")
print(f"axidelay testbench ready: maxDelay={max_delay} lfsrWidth={lfsr_width} burstStall={burst_stall} stats={stats_en}")
