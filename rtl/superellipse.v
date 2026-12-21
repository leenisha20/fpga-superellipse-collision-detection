// Inside if (dx/a)^4 + (dy/b)^4 <= 1. Units: decimetres.
module superellipse #(parameter B = 25) (
    input  signed [15:0] dx, dy,
    input         [9:0]  a,
    output               inside
);
    wire [15:0] ax = dx[15] ? -dx : dx;
    wire [15:0] ay = dy[15] ? -dy : dy;
    wire in_box = (ax <= a) && (ay <= B);   // quick reject, keeps numbers small

    wire [14:0] x = ax[9:0] * B;
    wire [14:0] y = ay[4:0] * a;
    wire [14:0] r = a * B;
    wire [29:0] x2 = x * x, y2 = y * y, r2 = r * r;
    wire [59:0] x4 = x2 * x2, y4 = y2 * y2, r4 = r2 * r2;

    assign inside = in_box && ({1'b0, x4} + y4 <= r4);
endmodule
