module tb_live;
    reg signed [15:0] dx, dy, dx_pred, dy_pred;
    reg [9:0] a;
    wire [1:0] flag;
    collision_check dut (.dx(dx), .dy(dy), .dx_pred(dx_pred),
                         .dy_pred(dy_pred), .a(a), .flag(flag));
    initial
        while ($fscanf(32'h8000_0000, "%d %d %d %d %d",
                       dx, dy, dx_pred, dy_pred, a) == 5) begin
            #1 $display("%0d", flag);
            $fflush;
        end
endmodule
