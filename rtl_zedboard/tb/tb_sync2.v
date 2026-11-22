`timescale 1ns/1ps
`default_nettype none
module tb_sync2 #(parameter integer NBEAT=45000) ();
  localparam integer WD=16, P=74304, IDXW=17, PHW=16;
  reg clk=0,rst_n=0; always #5 clk=~clk;
  reg [4*WD-1:0] beat[0:NBEAT-1]; initial $readmemh("tb/sync2_in.hex",beat);
  reg [4*WD-1:0] td; reg tv; wire tr;
  wire [4*WD-1:0] mo; wire mov; wire [IDXW-1:0] mstart; wire lock;
  wire signed [PHW-1:0] fphase; wire fpv;
  integer i=0, fd;
  sync_top_l2 #(.WD(WD),.P(P)) uT(.clk(clk),.rst_n(rst_n),.s_axis_tdata(td),.s_axis_tvalid(tv),
    .s_axis_tready(tr),.m_axis_tdata(mo),.m_axis_tvalid(mov),.m_start(mstart),.lock(lock),
    .frac_phase(fphase),.frac_phase_valid(fpv));
  always @(*) begin tv=rst_n && (i<NBEAT); td=beat[i<NBEAT?i:0]; end
  integer last_ms=-1, lk=0, fp=0, fpseen=0;
  initial fd=$fopen("tb/sync2_out.hex","w");
  always @(posedge clk) if(rst_n) begin
    if(tv&&tr) i<=i+1;
    if(lock) begin last_ms<=mstart; lk<=1; end
    if(fpv) begin fp<=fphase; fpseen<=1; end
    if(mov) begin $fwrite(fd,"%08x\n", mo[2*WD-1:0]); $fwrite(fd,"%08x\n", mo[4*WD-1:2*WD]); end // sample0 then sample1
  end
  initial begin rst_n=0; repeat(20)@(posedge clk); rst_n=1; wait(i>=NBEAT); repeat(100)@(posedge clk);
    $fclose(fd);
    $display("SYNC2 m_start=%0d lock=%0d frac_phase=%0d est_valid=%0d eps_hat=%f", last_ms, lk, fp, fpseen, fp/65536.0);
    $finish; end
endmodule
`default_nettype wire
