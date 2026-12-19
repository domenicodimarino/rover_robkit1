classdef DriveMode < Simulink.IntEnumType
    % Sottomodalita' di guida decisa dal chart Guida (specifiche sez. 4.1 e 4.10).
    enumeration
        MANUAL     (0)
        AUTONOMOUS (1)
    end
    methods (Static)
        function retVal = getDefaultValue()
            retVal = DriveMode.MANUAL;
        end
        function retVal = addClassNameToEnumNames()
            retVal = true;
        end
    end
end
