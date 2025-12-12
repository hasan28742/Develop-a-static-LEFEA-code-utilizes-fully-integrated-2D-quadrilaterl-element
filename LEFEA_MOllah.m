
%there are 5 driver block 
%it is explicitly mentioned in the code of starts and end of the driver
%active the desired driver it will call the FEA2D_Mollah.m function


%% -------------------- quick driver (Uniaxial Tensile 3.a.i) -start----------------
% geometry: unit square
Node_coord = [0 0; 1 0; 1 1; 0 1];   % nodes 1..4 counter-clockwise
Elem_conn  = [1 2 3 4];               % one quad element

E = 200e9; nu = 0.3;

% 6x6 isotropic Hooke in Voigt [xx yy zz xy yz zx]; we use plane-stress subblock
C = zeros(6);
C(1,1) = E/(1-nu^2);  C(1,2) = nu*E/(1-nu^2);
C(2,1) = C(1,2);      C(2,2) = C(1,1);
C(4,4) = E/(2*(1+nu));  % G = E/(2(1+nu))

Load_node = [];        % no point loads for this displacement-control test

% Prescribed displacements (uniaxial tension in x):
% left edge Ux=0 (nodes 1 & 4), kill rigid-body Uy at node 1,
% right edge Ux=+0.01 (nodes 2 & 3)
Disp_node = [
  1 1 0.00
  1 2 0.00
  2 1 0.01
  2 2 0.00
  3 1 0.01
  3 2 0.00
  4 1 0.00
  4 2 0.00
];

[NF, ND, Eps, Sig] = FEA2D_MOLLAH(Node_coord, Elem_conn, Load_node, Disp_node, C);
%% ---------------------end of uniaxil tensile----------------------------




%{
%% equal biaxial tensile loading--3.a.ii--starts---

% geometry: unit square
Node_coord = [0 0; 1 0; 1 1; 0 1];   % nodes 1..4 counter-clockwise
Elem_conn  = [1 2 3 4];

E = 200e9; nu = 0.3;

% 6x6 isotropic Hooke in Voigt [xx yy zz xy yz zx]; we use plane-stress subblock
C = zeros(6);
C(1,1) = E/(1-nu^2);  C(1,2) = nu*E/(1-nu^2);
C(2,1) = C(1,2);      C(2,2) = C(1,1);
C(4,4) = E/(2*(1+nu));  % G

Load_node = [];        % no point loads for this displacement-control test

% -------- Equal biaxial tensile loading (Ux = Uy = +Delta) --------
Delta = 0.01;

% Anchor to remove rigid body motion:
%   - Node 1: Ux=0, Uy=0
% Constrain edges to realize equal biaxial strain:
%   - Left edge (nodes 1,4): Ux = 0
%   - Bottom edge (nodes 1,2): Uy = 0
%   - Right edge (nodes 2,3): Ux = +Delta
%   - Top edge (nodes 3,4):   Uy = +Delta
% (At corner nodes the two constraints are compatible.)
Disp_node = [
  1 1 0.0    % node 1: Ux=0  (anchor)
  1 2 0.0    % node 1: Uy=0  (anchor)
  4 1 0.0    % node 4: Ux=0  (left edge)
  2 2 0.0    % node 2: Uy=0  (bottom edge)

  2 1 Delta  % node 2: Ux=+Δ (right edge)
  3 1 Delta  % node 3: Ux=+Δ (right edge)
  3 2 Delta  % node 3: Uy=+Δ (top edge)
  4 2 Delta  % node 4: Uy=+Δ (top edge)
];

[NF, ND, Eps, Sig] = FEA2D_MOLLAH(Node_coord, Elem_conn, Load_node, Disp_node, C);
%% end of equal biaxial--------------------

%}




%{

%%-Pure share 3.a.iii------------------------strats
Node_coord = [0 0; 1 0; 1 1; 0 1];   % nodes 1..4 counter-clockwise
Elem_conn  = [1 2 3 4];

E = 200e9; nu = 0.3;

% 6x6 isotropic Hooke in Voigt [xx yy zz xy yz zx]; we use plane-stress subblock
C = zeros(6);
C(1,1) = E/(1-nu^2);  C(1,2) = nu*E/(1-nu^2);
C(2,1) = C(1,2);      C(2,2) = C(1,1);
C(4,4) = E/(2*(1+nu));  % G

Load_node = [];        % no point loads for this displacement-control test

% -------- Pure shear (γxy = gamma) by displacement control --------
gamma_over_2 = 0.01;     % this is γ/2; so γ = 2*0.01 = 0.02

% Node coordinates (unit square): 1:(0,0), 2:(1,0), 3:(1,1), 4:(0,1)
% [node dof value]   dof: 1=Ux, 2=Uy
Disp_node = [
  1 1 0.0              % u1x = 0                    (y=0)
  1 2 0.0              % u1y = 0                    (x=0)

  2 1 0.0              % u2x = (γ/2)*y = 0          (y=0)
  2 2 0.0     % u2y = (γ/2)*x = γ/2        (x=1)

  3 1 gamma_over_2     % u3x = (γ/2)*y = γ/2        (y=1)
  3 2 0     % u3y = (γ/2)*x = γ/2        (x=1)

  4 1 gamma_over_2     % u4x = (γ/2)*y = γ/2        (y=1)
  4 2 0.0              % u4y = (γ/2)*x = 0          (x=0)
];
[NF, ND, Eps, Sig] = FEA2D_MOLLAH(Node_coord, Elem_conn, Load_node, Disp_node, C);
%% pure share end
%}







%{

%% start of pure bending----3.a.iv---------------
Node_coord = [0 0; 1 0; 1 1; 0 1];   % nodes 1..4 counter-clockwise
Elem_conn  = [1 2 3 4];

E = 200e9; nu = 0.3;

% 6x6 isotropic Hooke in Voigt [xx yy zz xy yz zx]; we use plane-stress subblock
C = zeros(6);
C(1,1) = E/(1-nu^2);  C(1,2) = nu*E/(1-nu^2);
C(2,1) = C(1,2);      C(2,2) = C(1,1);
C(4,4) = E/(2*(1+nu));  % G

Load_node = [];        % no point loads for this displacement-control test
 
Disp_node = [
  1 1 -0.01;  1 2 0;
  2 1 0.01;  2 2 0;
  3 1 -0.01;  3 2 0;
  4 1 0.01;  4 2 0
];
 
[NF, ND, Eps, Sig] = FEA2D_MOLLAH(Node_coord, Elem_conn, Load_node, Disp_node, C);
%end of pure bending------------------------

%}






%{
 %% Starting of uniaxial 25 elements---
 %% -------------------- driver: 5x5 uniaxial-x --------------------
nx = 5; ny = 5;                 % 5x5 equal mesh (25 elements)
Lx = 1.0; Ly = 1.0;             % unit square
[Node_coord, Elem_conn] = make_rect_Q4_mesh(nx, ny, Lx, Ly);

E = 200e9;  nu = 0.3;
% 6x6 isotropic Hooke (Voigt: [xx yy zz xy yz zx]) – we use its plane-stress subblock
C = zeros(6);
C(1,1) = E/(1-nu^2);  C(1,2) = nu*E/(1-nu^2);
C(2,1) = C(1,2);      C(2,2) = C(1,1);
C(4,4) = E/(2*(1+nu));   % G

Load_node = [];         % no point loads (displacement control)

Delta = 0.01;           % prescribed right-edge extension in x
tol   = 1e-12;

% node sets by geometry
left   = find(abs(Node_coord(:,1) - 0   ) < tol);     % x = 0
right  = find(abs(Node_coord(:,1) - Lx  ) < tol);     % x = Lx
bottom = find(abs(Node_coord(:,2) - 0   ) < tol);     % y = 0
anchor = intersect(left, bottom);                     % bottom-left node (kill rigid Uy)

% build Disp_node = [node dof value]
Disp_node = [
    left,   1*ones(numel(left),1),   zeros(numel(left),1);          % Ux=0 on left edge
    right,  1*ones(numel(right),1),  Delta*ones(numel(right),1);    % Ux=Delta on right edge
    anchor, 2*ones(numel(anchor),1), zeros(numel(anchor),1) ];        % Uy=0 at one node

% run
%[NF, ND, Eps, Sig] = FEA2D_MOLLAH(Node_coord, Elem_conn, Load_node, Disp_node, C);
 
%%
[NF, ND, Eps, Sig] = FEA2D_MOLLAH(Node_coord, Elem_conn, Load_node, Disp_node, C);
%% -----------------------------end-----------------


%}

function [Nodal_forces, Nodal_disp, Strain, Stress] = FEA2D_MOLLAH(Node_coord, Elem_conn, Load_node, Disp_node, C)
% Fully-integrated CPS4 (2×2 Gauss) small-strain plane-stress FE solver.
% Inputs/Outputs follow the project specification.

N  = size(Node_coord,1);                 % nodes
M  = size(Elem_conn,1);                  % elements
nd = 2;                                  % dof/node
neq = nd*N;

% Use the plane-stress submatrix of the provided 6x6 Hooke
D2 = C([1 2 4],[1 2 4]);                 % [sx sy txy] = D2*[ex ey gxy]

K = zeros(neq,neq);
f = zeros(neq,1);
Ke_all = cell(M,1);                      % to print later

% --------- assemble global stiffness ----------
for e = 1:M
    nodes = Elem_conn(e,:);              % [n1 n2 n3 n4] (CCW!)
    Xe    = Node_coord(nodes,:);         % (4x2)
    edofs = node2dofs(nodes);            % (1x8)
    ke = zeros(8,8);

    [w,xi] = gauss2x2();
    for i = 1:2
      for j = 1:2
        eta = xi(i);  psi = xi(j);
        [B, detJ] = Bmatrix_Q4(eta,psi,Xe);     % 3x8, detJ>0
        ke = ke + (B.'*D2*B) * detJ * w(i)*w(j);
      end
    end

    K(edofs,edofs) = K(edofs,edofs) + ke;
    Ke_all{e} = ke;                      % save element stiffness
end

% --------- nodal point loads ----------
if ~isempty(Load_node)
  for r = 1:size(Load_node,1)
    n   = Load_node(r,1);
    dof = Load_node(r,2);    % 1=x, 2=y
    val = Load_node(r,3);
    g   = (n-1)*nd + dof;
    f(g) = f(g) + val;
  end
end

% --------- essential BCs (Dirichlet) ----------
isFix = false(neq,1);  d_fix = zeros(neq,1);
if ~isempty(Disp_node)
  for r = 1:size(Disp_node,1)
    n   = Disp_node(r,1);
    dof = Disp_node(r,2);
    val = Disp_node(r,3);
    g        = (n-1)*nd + dof;
    isFix(g) = true;
    d_fix(g) = val;
  end
end

free = find(~isFix);  fix = find(isFix);
KFF = K(free,free);   KFE = K(free,fix);
fF  = f(free);        dE  = d_fix(fix);

dF = KFF \ (fF - KFE*dE);

d = zeros(neq,1);
d(fix)  = dE;
d(free) = dF;

% reactions
R = K*d - f;

% outputs
Ux = d(1:2:end);  Uy = d(2:2:end);
Nodal_disp   = [Ux Uy];
Rx = R(1:2:end);  Ry = R(2:2:end);
Nodal_forces = [Rx Ry];

% strains/stresses at the 4 Gauss points (per element)
Strain = zeros(M,6,4);
Stress = zeros(M,6,4);
[~,xi] = gauss2x2();

for e = 1:M
  nodes = Elem_conn(e,:);
  Xe    = Node_coord(nodes,:);
  edofs = node2dofs(nodes);
  de    = d(edofs);

  k = 0;
  for i = 1:2
    for j = 1:2
      eta = xi(i);  psi = xi(j);
      [B, ~] = Bmatrix_Q4(eta,psi,Xe);
      eps3 = B*de;                   % [ex; ey; gxy]
      sig3 = D2*eps3;                % [sx; sy; txy]

      eps6 = zeros(6,1); eps6([1 2 4]) = eps3;
      sig6 = zeros(6,1); sig6([1 2 4]) = sig3;

      k = k+1;
      Strain(e,:,k) = eps6.';
      Stress(e,:,k) = sig6.';
    end
  end
end

% --------- quick plot (no printing here!) ----------
plot_undeformed_deformed(Node_coord, Elem_conn, Nodal_disp);

% --------- command-window report (PRINTS) ----------
format shortE; format compact;
fprintf('\n=== Project-required outputs ===\n');
fprintf('Nodes: %d   Elements: %d\n', size(Node_coord,1), size(Elem_conn,1));

% (a) 6×6 Hooke matrix C
fprintf('\nC (6x6) Hooke matrix (Pa):\n');
disp(C);

% (b) Element stiffness matrices ke (8×8)
for e = 1:M
    fprintf('\nElement %d stiffness ke (8x8) in DOF order [u1x u1y u2x u2y u3x u3y u4x u4y] (N/m):\n', e);
    disp(Ke_all{e});
end

% (c) Nodal displacements (Ux, Uy)
fprintf('\nNodal_disp (N x 2)  [Ux Uy] (m):\n');
disp(Nodal_disp);

% (d) Nodal forces (reactions at constrained DOFs)
fprintf('Nodal_forces (N x 2) [Rx Ry] (N):\n');
disp(Nodal_forces);

% (e) Strain/Stress at 4 Gauss points (per element)
for e = 1:M
    S_e = squeeze(Strain(e,:,:));   % 6 × 4  -> [exx; eyy; ezz; exy; eyz; ezx]
    T_e = squeeze(Stress(e,:,:));    % 6 × 4  -> [sxx; syy; szz; txy; tyz; tzx]
    fprintf('\nElement %d: Strain (6x4) [exx eyy ezz exy eyz ezx] at 4 Gauss points:\n', e);
    disp(S_e);
    fprintf('Element %d: Stress (6x4) [sxx syy szz txy tyz tzx] at 4 Gauss points (Pa):\n', e);
    disp(T_e);
end
end

% ======================= helpers =======================

function edofs = node2dofs(nodes)
% Map [n1 n2 n3 n4] -> [u1x u1y u2x u2y u3x u3y u4x u4y]
edofs = reshape([2*nodes-1; 2*nodes],1,8);
end

function [w,xi] = gauss2x2()
xi = [-1 1]/sqrt(3);
w  = [1 1];
end

function [N, dN_deta, dN_dpsi] = shape_Q4(eta,psi)
% Bilinear Q4 shape functions + derivatives in (eta,psi)
N1 = 0.25*(1-eta)*(1-psi);
N2 = 0.25*(1+eta)*(1-psi);
N3 = 0.25*(1+eta)*(1+psi);
N4 = 0.25*(1-eta)*(1+psi);
N  = [N1 N2 N3 N4];

dN_deta = 0.25*[-(1-psi),  (1-psi),  (1+psi), -(1+psi)];
dN_dpsi = 0.25*[-(1-eta), -(1+eta),  (1+eta),  (1-eta)];
end

function [B, detJ] = Bmatrix_Q4(eta,psi,Xe)
% Build 3x8 B for plane stress at (eta,psi).
[~, dN_deta, dN_dpsi] = shape_Q4(eta,psi);
GN   = [dN_deta; dN_dpsi];      % 2x4
J    = GN * Xe;                 % 2x2
detJ = det(J);
if detJ <= 0
  error('Negative/zero detJ: check element node ordering (must be CCW).');
end

dN_dxy = J \ GN;                % 2x4  (row1 = d()/dx, row2 = d()/dy)
B = [ dN_dxy(1,1) 0            dN_dxy(1,2) 0            dN_dxy(1,3) 0            dN_dxy(1,4) 0;
      0            dN_dxy(2,1) 0            dN_dxy(2,2) 0            dN_dxy(2,3) 0            dN_dxy(2,4);
      dN_dxy(2,1) dN_dxy(1,1) dN_dxy(2,2) dN_dxy(1,2) dN_dxy(2,3) dN_dxy(1,3) dN_dxy(2,4) dN_dxy(1,4) ];
end

function plot_undeformed_deformed(Node_coord, Elem_conn, Nodal_disp)
% plotting only; no printing/state here
Ux = Nodal_disp(:,1);  Uy = Nodal_disp(:,2);
Lref = max(max(Node_coord)-min(Node_coord)); if Lref==0, Lref=1; end
umax = max(sqrt(Ux.^2+Uy.^2));
sf   = (umax<1e-14) * 1.0 + (umax>=1e-14) * (0.05*Lref/umax); %scaling factor .05

def = Node_coord + sf*[Ux Uy];
figure; hold on; axis equal; grid on; box on;
for e = 1:size(Elem_conn,1)
  nn = Elem_conn(e,:);
  rr = [nn nn(1)];
  plot(Node_coord(rr,1), Node_coord(rr,2),'k-','LineWidth',1.5);
  plot(def(rr,1),        def(rr,2),       'r-','LineWidth',1.5);
end
 %% -------------------- quick driver (example) --------------------
 
 %%uniaxial load single element
 %{
% geometry: unit square
Node_coord = [0 0; 1 0; 1 1; 0 1];   % nodes 1..4 counter-clockwise
Elem_conn  = [1 2 3 4];               % one quad element

E = 200e9; nu = 0.3;

% 6x6 isotropic Hooke in Voigt [xx yy zz xy yz zx]; we use plane-stress subblock
C = zeros(6);
C(1,1) = E/(1-nu^2);  C(1,2) = nu*E/(1-nu^2);
C(2,1) = C(1,2);      C(2,2) = C(1,1);
C(4,4) = E/(2*(1+nu));  % G = E/(2(1+nu))

Load_node = [];        % no point loads for this displacement-control test

% Prescribed displacements (uniaxial tension in x):
% left edge Ux=0 (nodes 1 & 4), kill rigid-body Uy at node 1,
% right edge Ux=+0.01 (nodes 2 & 3)
Disp_node = [
  1 1 0.00
  1 2 0.00
  4 1 0.00
  2 1 0.01
  3 1 0.01
];
 %}

 %uniaxial 25 elements
 %% -------------------- driver: 5x5 uniaxial-x --------------------
nx = 5; ny = 5;                 % 5x5 equal mesh (25 elements)
Lx = 1.0; Ly = 1.0;             % unit square
[Node_coord, Elem_conn] = make_rect_Q4_mesh(nx, ny, Lx, Ly);

E = 200e9;  nu = 0.3;
% 6x6 isotropic Hooke (Voigt: [xx yy zz xy yz zx]) – we use its plane-stress subblock
C = zeros(6);
C(1,1) = E/(1-nu^2);  C(1,2) = nu*E/(1-nu^2);
C(2,1) = C(1,2);      C(2,2) = C(1,1);
C(4,4) = E/(2*(1+nu));   % G

Load_node = [];         % no point loads (displacement control)

Delta = 0.01;           % prescribed right-edge extension in x
tol   = 1e-12;

% node sets by geometry
left   = find(abs(Node_coord(:,1) - 0   ) < tol);     % x = 0
right  = find(abs(Node_coord(:,1) - Lx  ) < tol);     % x = Lx
bottom = find(abs(Node_coord(:,2) - 0   ) < tol);     % y = 0
anchor = intersect(left, bottom);                     % bottom-left node (kill rigid Uy)

% build Disp_node = [node dof value]
Disp_node = [
    left,   1*ones(numel(left),1),   zeros(numel(left),1);          % Ux=0 on left edge
    right,  1*ones(numel(right),1),  Delta*ones(numel(right),1);    % Ux=Delta on right edge
    anchor, 2*ones(numel(anchor),1), zeros(numel(anchor),1) ];        % Uy=0 at one node

% run
%[NF, ND, Eps, Sig] = FEA2D_MOLLAH(Node_coord, Elem_conn, Load_node, Disp_node, C);
 
%%
[NF, ND, Eps, Sig] = FEA2D_MOLLAH(Node_coord, Elem_conn, Load_node, Disp_node, C);
%% ---------------------------------------------------------------


function [Nodal_forces, Nodal_disp, Strain, Stress] = FEA2D_MOLLAH(Node_coord, Elem_conn, Load_node, Disp_node, C)
% Fully-integrated CPS4 (2×2 Gauss) small-strain plane-stress FE solver.
% Inputs/Outputs follow the project specification.

N  = size(Node_coord,1);                 % nodes
M  = size(Elem_conn,1);                  % elements
nd = 2;                                  % dof/node
neq = nd*N;

% Use the plane-stress submatrix of the provided 6x6 Hooke
D2 = C([1 2 4],[1 2 4]);                 % [sx sy txy] = D2*[ex ey gxy]

K = zeros(neq,neq);
f = zeros(neq,1);
Ke_all = cell(M,1);                      % to print later

% --------- assemble global stiffness ----------
for e = 1:M
    nodes = Elem_conn(e,:);              % [n1 n2 n3 n4] (CCW!)
    Xe    = Node_coord(nodes,:);         % (4x2)
    edofs = node2dofs(nodes);            % (1x8)
    ke = zeros(8,8);

    [w,xi] = gauss2x2();
    for i = 1:2
      for j = 1:2
        eta = xi(i);  psi = xi(j);
        [B, detJ] = Bmatrix_Q4(eta,psi,Xe);     % 3x8, detJ>0
        ke = ke + (B.'*D2*B) * detJ * w(i)*w(j);
      end
    end

    K(edofs,edofs) = K(edofs,edofs) + ke;
    Ke_all{e} = ke;                      % save element stiffness
end

% --------- nodal point loads ----------
if ~isempty(Load_node)
  for r = 1:size(Load_node,1)
    n   = Load_node(r,1);
    dof = Load_node(r,2);    % 1=x, 2=y
    val = Load_node(r,3);
    g   = (n-1)*nd + dof;
    f(g) = f(g) + val;
  end
end

% --------- essential BCs (Dirichlet) ----------
isFix = false(neq,1);  d_fix = zeros(neq,1);
if ~isempty(Disp_node)
  for r = 1:size(Disp_node,1)
    n   = Disp_node(r,1);
    dof = Disp_node(r,2);
    val = Disp_node(r,3);
    g        = (n-1)*nd + dof;
    isFix(g) = true;
    d_fix(g) = val;
  end
end

free = find(~isFix);  fix = find(isFix);
KFF = K(free,free);   KFE = K(free,fix);
fF  = f(free);        dE  = d_fix(fix);

dF = KFF \ (fF - KFE*dE);

d = zeros(neq,1);
d(fix)  = dE;
d(free) = dF;

% reactions
R = K*d - f;

% outputs
Ux = d(1:2:end);  Uy = d(2:2:end);
Nodal_disp   = [Ux Uy];
Rx = R(1:2:end);  Ry = R(2:2:end);
Nodal_forces = [Rx Ry];

% strains/stresses at the 4 Gauss points (per element)
Strain = zeros(M,6,4);
Stress = zeros(M,6,4);
[~,xi] = gauss2x2();

for e = 1:M
  nodes = Elem_conn(e,:);
  Xe    = Node_coord(nodes,:);
  edofs = node2dofs(nodes);
  de    = d(edofs);

  k = 0;
  for i = 1:2
    for j = 1:2
      eta = xi(i);  psi = xi(j);
      [B, ~] = Bmatrix_Q4(eta,psi,Xe);
      eps3 = B*de;                   % [ex; ey; gxy]
      sig3 = D2*eps3;                % [sx; sy; txy]

      eps6 = zeros(6,1); eps6([1 2 4]) = eps3;
      sig6 = zeros(6,1); sig6([1 2 4]) = sig3;

      k = k+1;
      Strain(e,:,k) = eps6.';
      Stress(e,:,k) = sig6.';
    end
  end
end

% --------- quick plot (no printing here!) ----------
plot_undeformed_deformed(Node_coord, Elem_conn, Nodal_disp);

% --------- command-window report (PRINTS) ----------
format shortE; format compact;
fprintf('\n=== Project-required outputs ===\n');
fprintf('Nodes: %d   Elements: %d\n', size(Node_coord,1), size(Elem_conn,1));

% (a) 6×6 Hooke matrix C
fprintf('\nC (6x6) Hooke matrix (Pa):\n');
disp(C);

% (b) Element stiffness matrices ke (8×8)
for e = 1:M
    fprintf('\nElement %d stiffness ke (8x8) in DOF order [u1x u1y u2x u2y u3x u3y u4x u4y] (N/m):\n', e);
    disp(Ke_all{e});
end

% (c) Nodal displacements (Ux, Uy)
fprintf('\nNodal_disp (N x 2)  [Ux Uy] (m):\n');
disp(Nodal_disp);

% (d) Nodal forces (reactions at constrained DOFs)
fprintf('Nodal_forces (N x 2) [Rx Ry] (N):\n');
disp(Nodal_forces);

% (e) Strain/Stress at 4 Gauss points (per element)
for e = 1:M
    S_e = squeeze(Strain(e,:,:));   % 6 × 4  -> [exx; eyy; ezz; exy; eyz; ezx]
    T_e = squeeze(Stress(e,:,:));    % 6 × 4  -> [sxx; syy; szz; txy; tyz; tzx]
    fprintf('\nElement %d: Strain (6x4) [exx eyy ezz exy eyz ezx] at 4 Gauss points:\n', e);
    disp(S_e);
    fprintf('Element %d: Stress (6x4) [sxx syy szz txy tyz tzx] at 4 Gauss points (Pa):\n', e);
    disp(T_e);
end
end

% ======================= helpers =======================

function edofs = node2dofs(nodes)
% Map [n1 n2 n3 n4] -> [u1x u1y u2x u2y u3x u3y u4x u4y]
edofs = reshape([2*nodes-1; 2*nodes],1,8);
end

function [w,xi] = gauss2x2()
xi = [-1 1]/sqrt(3);
w  = [1 1];
end

function [N, dN_deta, dN_dpsi] = shape_Q4(eta,psi)
% Bilinear Q4 shape functions + derivatives in (eta,psi)
N1 = 0.25*(1-eta)*(1-psi);
N2 = 0.25*(1+eta)*(1-psi);
N3 = 0.25*(1+eta)*(1+psi);
N4 = 0.25*(1-eta)*(1+psi);
N  = [N1 N2 N3 N4];

dN_deta = 0.25*[-(1-psi),  (1-psi),  (1+psi), -(1+psi)];
dN_dpsi = 0.25*[-(1-eta), -(1+eta),  (1+eta),  (1-eta)];
end

function [B, detJ] = Bmatrix_Q4(eta,psi,Xe)
% Build 3x8 B for plane stress at (eta,psi).
[~, dN_deta, dN_dpsi] = shape_Q4(eta,psi);
GN   = [dN_deta; dN_dpsi];      % 2x4
J    = GN * Xe;                 % 2x2
detJ = det(J);
if detJ <= 0
  error('Negative/zero detJ: check element node ordering (must be CCW).');
end

dN_dxy = J \ GN;                % 2x4  (row1 = d()/dx, row2 = d()/dy)
B = [ dN_dxy(1,1) 0            dN_dxy(1,2) 0            dN_dxy(1,3) 0            dN_dxy(1,4) 0;
      0            dN_dxy(2,1) 0            dN_dxy(2,2) 0            dN_dxy(2,3) 0            dN_dxy(2,4);
      dN_dxy(2,1) dN_dxy(1,1) dN_dxy(2,2) dN_dxy(1,2) dN_dxy(2,3) dN_dxy(1,3) dN_dxy(2,4) dN_dxy(1,4) ];
end
%{
%ok
function plot_undeformed_deformed(Node_coord, Elem_conn, Nodal_disp)
% plotting only; no printing/state here
Ux = Nodal_disp(:,1);  Uy = Nodal_disp(:,2);
Lref = max(max(Node_coord)-min(Node_coord)); if Lref==0, Lref=1; end
umax = max(sqrt(Ux.^2+Uy.^2));
sf   = (umax<1e-14) * 1.0 + (umax>=1e-14) * (0.05*Lref/umax); %scaling factor .05

def = Node_coord + sf*[Ux Uy];
figure; hold on; axis equal; grid on; box on;
for e = 1:size(Elem_conn,1)
  nn = Elem_conn(e,:);
  rr = [nn nn(1)];
  plot(Node_coord(rr,1), Node_coord(rr,2),'k-','LineWidth',1.5);
  plot(def(rr,1),        def(rr,2),       'r-','LineWidth',1.5);
end
 

legend('undeformed','deformed'); xlabel('x'); ylabel('y');
title('Undeformed & deformed mesh (scaled=.05)');
end
%}
function plot_undeformed_deformed(Node_coord, Elem_conn, Nodal_disp)
% Overlay undeformed & deformed mesh and label node/element numbers.
% No toolbox functions used.

Ux = Nodal_disp(:,1);
Uy = Nodal_disp(:,2);

% Reference lengths (avoid range())
xspan = max(Node_coord(:,1)) - min(Node_coord(:,1));
yspan = max(Node_coord(:,2)) - min(Node_coord(:,2));
Lref  = max([xspan, yspan, 1]);    % >= 1 to avoid zeros

% Deformation scale
umax = max(hypot(Ux,Uy));
if umax < 1e-14
    sf = 1.0;
else
    sf = 0.05 * Lref / umax;       % tweak 0.05 if you want more/less exaggeration
end

def = Node_coord + sf*[Ux Uy];

figure; hold on; axis equal; grid on; box on;

% draw meshes
for e = 1:size(Elem_conn,1)
    nn = Elem_conn(e,:);
    ring = [nn nn(1)];
    plot(Node_coord(ring,1), Node_coord(ring,2), 'k-', 'LineWidth', 1.5);   % undeformed
    plot(def(ring,1),        def(ring,2),        'r-', 'LineWidth', 1.5);   % deformed
end

% --- node numbers (undeformed positions) ---
dx = 0.015*Lref;   % small offset so text isn't on the line
dy = 0.015*Lref;
for n = 1:size(Node_coord,1)
    text(Node_coord(n,1)+dx, Node_coord(n,2)+dy, sprintf('%d',n), ...
        'FontSize',9, 'FontWeight','bold', 'Color','k', ...
        'HorizontalAlignment','left', 'VerticalAlignment','bottom');
end

% --- element numbers at centroids (optional) ---
for e = 1:size(Elem_conn,1)
    ctr = mean(Node_coord(Elem_conn(e,:),:),1);
    text(ctr(1), ctr(2), sprintf('%d',e), ...
        'FontSize',9, 'FontWeight','bold', 'Color',[0 0.4 0.8]);
end

legend('undeformed','deformed');
xlabel('x'); ylabel('y');
%title(sprintf('Undeformed & deformed mesh (scale = %.3g)', sf));
end

%% --------------------------------------------------- 
function [Node_coord, Elem_conn] = make_rect_Q4_mesh(nx, ny, Lx, Ly)
% Generates a structured Q4 mesh on [0,Lx]×[0,Ly] with nx×ny elements.
% Node order: row-major (left→right across x, then bottom→top in y).
% Element connectivity: [bl br tr tl] (counter-clockwise).

%[xg, yg] = meshgrid(linspace(0, Lx, nx+1), linspace(0, Ly, ny+1));
%Node_coord = [xg.'(:), yg.'(:)];     % transpose before (:) to get row-major order
[xg, yg] = meshgrid(linspace(0,Lx,nx+1), linspace(0,Ly,ny+1));
Node_coord = [reshape(xg.',[],1), reshape(yg.',[],1)];



Elem_conn = zeros(ny*nx, 4);
e = 0;
stride = nx + 1;                      % nodes per row
for j = 1:ny          % row (bottom→top)
    for i = 1:nx      % col (left→right)
        n1 = (j-1)*stride + i;       % bottom-left
        n2 = n1 + 1;                  % bottom-right
        n3 = n2 + stride;             % top-right
        n4 = n1 + stride;             % top-left
        e = e + 1;
        Elem_conn(e,:) = [n1 n2 n3 n4];   % CCW
    end
end
end


legend('undeformed','deformed'); xlabel('x'); ylabel('y');
title('Undeformed & deformed mesh (scaled=.05)');
end
%% --------------------------------------------------- 
function [Node_coord, Elem_conn] = make_rect_Q4_mesh(nx, ny, Lx, Ly)
% Generates a structured Q4 mesh on [0,Lx]×[0,Ly] with nx×ny elements.
% Node order: row-major (left→right across x, then bottom→top in y).
% Element connectivity: [bl br tr tl] (counter-clockwise).

%[xg, yg] = meshgrid(linspace(0, Lx, nx+1), linspace(0, Ly, ny+1));
%Node_coord = [xg.'(:), yg.'(:)];     % transpose before (:) to get row-major order
[xg, yg] = meshgrid(linspace(0,Lx,nx+1), linspace(0,Ly,ny+1));
Node_coord = [reshape(xg.',[],1), reshape(yg.',[],1)];



Elem_conn = zeros(ny*nx, 4);
e = 0;
stride = nx + 1;                      % nodes per row
for j = 1:ny          % row (bottom→top)
    for i = 1:nx      % col (left→right)
        n1 = (j-1)*stride + i;       % bottom-left
        n2 = n1 + 1;                  % bottom-right
        n3 = n2 + stride;             % top-right
        n4 = n1 + stride;             % top-left
        e = e + 1;
        Elem_conn(e,:) = [n1 n2 n3 n4];   % CCW
    end
end
end

