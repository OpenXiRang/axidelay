module busprobe_props (
  input logic        clk,
  input logic        rst_n,
  input logic        p_valid,
  input logic [31:0] p_payload,
  input logic        p_ready
);
  logic        violation, up_ready;
  logic [31:0] err_cnt, arch_id;
  logic [2:0]  cyc;
  logic        sh_stalled, sh_viol;
  logic [31:0] sh_pay;

  mkBusprobeFormalTop dut (
    .CLK(clk),
    .RST_N(rst_n),
    .probeSample_valid(p_valid),
    .probeSample_payload(p_payload),
    .probeSample_ready(p_ready),
    .probeViolation(violation),
    .probeErrCount(err_cnt),
    .EN_readArchId(1'b1),
    .readArchId(arch_id),
    .RDY_readArchId(),
    .upReady(up_ready)
  );

  initial cyc = 3'd0;
  always @(*) assume (rst_n == (cyc != 3'd0));

  always @(posedge clk) begin
    cyc <= (cyc == 3'd7) ? 3'd7 : (cyc + 3'd1);
    if (!rst_n) begin
      sh_stalled <= 1'b0;
      sh_viol    <= 1'b0;
      sh_pay     <= 32'd0;
    end else begin
      if (sh_stalled && (!p_valid || p_payload != sh_pay)) begin
        sh_viol <= 1'b1;
      end
      sh_stalled <= p_valid && !p_ready;
      sh_pay     <= p_payload;
    end
  end

  always @(posedge clk) if (rst_n) begin
    p_sched001_payload_hold: assert (violation == sh_viol);
    p_arch_id_const:         assert (arch_id == 32'h0800_0001);
  end
endmodule
