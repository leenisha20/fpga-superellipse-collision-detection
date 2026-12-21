`timescale 1ns/1ns
module tb_collision;
    reg signed [15:0] dx, dy, dx_pred, dy_pred;
    reg [9:0] a;
    wire [1:0] flag;
    integer g, f, n, expected, tested = 0, errors = 0;
    reg [8*100:1] header;

    collision_check dut (.dx(dx), .dy(dy), .dx_pred(dx_pred),
                         .dy_pred(dy_pred), .a(a), .flag(flag));

    initial begin
        $dumpfile("results/collision.vcd");
        $dumpvars(0, tb_collision);
        g = $fopen("results/verilog_flags.txt", "w");
        f = $fopen("results/vectors.csv", "r");
        if (f == 0) begin $display("vectors.csv not found"); $finish; end
        n = $fgets(header, f);
        while ($fscanf(f, "%d,%d,%d,%d,%d,%d\n",
                       dx, dy, dx_pred, dy_pred, a, expected) == 6) begin
            #10;
            tested = tested + 1;
            $fdisplay(g, "%0d", flag);
            if (flag !== expected) errors = errors + 1;
        end
        $display("tested=%0d errors=%0d", tested, errors);
        $finish;
    end
endmodule
