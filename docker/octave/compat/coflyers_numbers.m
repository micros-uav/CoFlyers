function x = coflyers_numbers(file_name)
%COFLYERS_NUMBERS All numeric literals of a generated parameter file
%   (comment lines skipped), used to compare generated files.
lines = strsplit(fileread(file_name), "\n");
lines = lines(cellfun(@(l) isempty(regexp(l, '^\s*%', 'once')), lines));
tok = regexp(strjoin(lines, "\n"), '[-+]?\d+\.\d+(?:[eE][-+]?\d+)?', 'match');
x = str2double(tok);
end
