function [R] = R_Matrix(i, j, D1, D2, D3, D4, NoiseVar)
    R_factor = [D1(i, j)^2+D2(i, j)^2, D1(i, j)^2, D1(i, j)^2, -D2(i, j)^2, -D2(i, j)^2, 0;
                D1(i, j)^2, D1(i, j)^2+D3(i, j)^2, D1(i, j)^2, -D3(i, j)^2, 0, -D3(i, j)^2;
                D1(i, j)^2, D1(i, j)^2, D1(i, j)^2+D4(i, j)^2, 0, D4(i, j)^2, D4(i, j)^2;
                -D2(i, j)^2, D3(i, j)^2, 0, D2(i, j)^2+D3(i, j)^2, D2(i, j)^2, -D3(i, j)^2;
                -D2(i, j)^2, 0, D4(i, j)^2, D2(i, j)^2, D2(i, j)^2+D4(i, j)^2, D4(i, j)^2;
                0, -D3(i, j)^2, D4(i, j)^2, -D3(i, j)^2, D4(i, j)^2, D3(i, j)^2+D4(i, j)^2];
    R = 4 * NoiseVar * R_factor;
end