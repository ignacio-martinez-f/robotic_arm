function r = attach_payload(robot, mass, offset, name)
%ATTACH_PAYLOAD  Cuelga una masa puntual del efector, en memoria.
%
%   r = ATTACH_PAYLOAD(robot, mass, offset)        nombre por defecto "payload"
%   r = ATTACH_PAYLOAD(robot, mass, offset, name)
%
%   mass   [kg] masa puntual
%   offset [m]  voladizo sobre el eje de la herramienta (+X del efector)
%
%   NO MODIFICA EL URDF. Trabaja sobre una copia del rigidBodyTree en memoria:
%   el archivo en disco sigue describiendo el brazo sin herramienta, que es lo
%   que consume ROS2. La carga es un parametro del estudio (la Fase 3 la barre de
%   0 a 3 kg), asi que no puede vivir en un archivo estatico.
%
%   POR QUE UN CUERPO Y NO externalForce: externalForce solo representa el PESO.
%   Con la carga en voladizo y el brazo acelerando falta su INERCIA (y los
%   terminos de Coriolis que genera). Colgandola como cuerpo rigido,
%   inverseDynamics la trata de forma exacta y el resultado queda consistente
%   con el modelo de masa puntual de la Fase 3 (ver load_terms.m).
%
%   El tensor de inercia es nulo porque una masa puntual no tiene inercia propia
%   respecto de su centro de masa; toda su contribucion aparece por Steiner al
%   componer la cadena, que es justo lo que hace el arbol.

    if nargin < 4 || isempty(name), name = "payload"; end

    r = copy(robot);
    b = rigidBody(char(name));
    b.Mass          = mass;
    b.CenterOfMass  = [0 0 0];
    b.Inertia       = [0 0 0 0 0 0];        % masa puntual: sin inercia propia

    jnt = rigidBodyJoint(char(name + "_fixed"), "fixed");
    setFixedTransform(jnt, trvec2tform([offset 0 0]));
    b.Joint = jnt;

    addBody(r, b, "end_efector");
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
