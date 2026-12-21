module collision_check (
    input  signed [15:0] dx, dy, dx_pred, dy_pred,
    input         [9:0]  a,
    output        [1:0]  flag      // 0 safe, 1 warning, 2 danger
);
    wire now, later;
    superellipse u_now   (.dx(dx),      .dy(dy),      .a(a), .inside(now));
    superellipse u_later (.dx(dx_pred), .dy(dy_pred), .a(a), .inside(later));

    assign flag = now ? 2'd2 : later ? 2'd1 : 2'd0;
endmodule
