function dU = qp_cd_box(H, f, lb, ub) %#codegen
%QP_CD_BOX  QP caja via descenso por coordenadas (sin Optimization Toolbox).
%
%  Resuelve: min_{dU}  (1/2) dU'*H*dU + f'*dU   s.a.  lb <= dU <= ub
%
%  Método: descenso por coordenadas de Gauss-Seidel sobre el primal.
%  Para H definida positiva, converge monotónicamente con tasa
%  O(1 - rw/lambda_max(H)).  Para H = F'F + rw*I con rw = 6.5, la
%  convergencia es garantizada y típicamente alcanzada en < 30 iteraciones.
%
%  Complejidad: O(n^2 * max_iter) con n = Nc = 3.
%
%  Referencia: Bertsekas (1999), "Nonlinear Programming" Sec. 2.7,
%  Athena Scientific.  Aplicable al QP de Wang (2009) por ser H PD y
%  restricciones de caja separables por coordenada.
%
%  ENTRADAS:
%    H    — Hessiana (Nc x Nc), definida positiva
%    f    — gradiente lineal (Nc x 1)
%    lb   — cota inferior por componente (Nc x 1)
%    ub   — cota superior por componente (Nc x 1)
%
%  SALIDA:
%    dU   — solución óptima (Nc x 1)
%
%  Autor: Proyecto Tesis MPC-Boost — Universidad Distrital FJC, 2026

H  = full(H);
Hd = diag(H);                            % H(i,i) >= rw > 0 (garantizado)
dU = min(ub, max(lb, zeros(length(f), 1)));
g  = H * dU + f;                         % gradiente inicial

for iter = 1:50
    dU_prev = dU;
    for i = 1:length(dU)
        dU_new = min(ub(i), max(lb(i), dU(i) - g(i) / Hd(i)));
        diff   = dU_new - dU(i);
        if diff ~= 0
            g    = g + H(:, i) * diff;   % actualización rank-1 del gradiente
            dU(i) = dU_new;
        end
    end
    if max(abs(dU - dU_prev)) < 1e-9
        break
    end
end
end
