classdef H7Mode < Simulink.IntEnumType
    % Modo del rover deciso dal supervisore della H7 (specifiche sez. 4.10).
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
