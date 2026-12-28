function check_part(ctrl, name, classes)
%CHECK_PART Check a part of a controller.
%   CHECK_PART(CTRL, NAME, CLASSES) raises an error if the part CTRL.(NAME) is not
%   of one of the classes CLASSES (a class name or a cell array of them), or if its
%   arguments par and T_s are not those of the controller CTRL.
part = ctrl.(name);
motulator.internal.check_class(part, classes);
for arg = {'par', 'T_s'}
    if isprop(part, arg{1}) && ~isequal(part.(arg{1}), ctrl.(arg{1}))
        error('motulator:arguments', ...
            '%s: the %s of the %s must be that of the controller.', class(ctrl), ...
            arg{1}, name);
    end
end
end
