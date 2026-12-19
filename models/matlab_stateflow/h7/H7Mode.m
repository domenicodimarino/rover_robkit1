classdef H7Mode < Simulink.IntEnumType
    % Modo del rover deciso dal supervisore della H7 (specifiche sez. 4.10).
    % Stessi numeri di fsm_state della G4 (campo fsm_state di CMD_H7/CMD_G4).
    % op_mode del CAN (rover_op_mode_t, STOP = 4) si ricava da h7_mode e
    % speed_level: DEGRADED -> DEGRADED_L1/L2, FAULT_STOP -> STOP.
    enumeration
        INIT        (0)
        OPERATIONAL (1)
        DEGRADED    (2)
        FAULT_STOP  (3)
    end
    methods (Static)
        function retVal = getDefaultValue()
            retVal = H7Mode.INIT;
        end
        function retVal = addClassNameToEnumNames()
            retVal = true;
        end
    end
end
