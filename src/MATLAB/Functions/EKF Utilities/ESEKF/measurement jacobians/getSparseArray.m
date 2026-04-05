function array = getSparseArray(matrix)

matrixArray = matrix.';
matrixArray = matrixArray(:);

idx = 1;
for(i = 1:length(matrixArray))
    if(~isequal(matrixArray(i), sym(0)))
        array(idx) = matrixArray(i);
        idx = idx + 1;
    end
end

array = array.';

end