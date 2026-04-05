function [row_ptr, row_len, col_idx, values] = csr_from_matrix(M)

    [rows, cols, vals] = find(M);   % non-zero entries

    % sort row-major (row first, then column)
    data = sortrows([rows cols vals], [1 2]);

    rows = data(:,1);
    cols = data(:,2);
    vals = data(:,3);

    nrows = size(M,1);
    nnz   = length(vals);

    row_ptr = zeros(nrows,1);
    row_len = zeros(nrows,1);
    col_idx = zeros(nnz,1);
    values  = zeros(nnz,1);

    current_row = 1;
    ptr = 0;

    for k = 1:nnz
        r = rows(k);
        c = cols(k);

        % advance row pointer until we reach r
        while current_row < r
            row_ptr(current_row) = ptr;
            current_row = current_row + 1;
        end

        % if first element of this row, set pointer
        if row_len(r) == 0
            row_ptr(r) = ptr;
        end

        % store entry
        col_idx(ptr+1) = c - 1;   % convert to 0-based
        values(ptr+1)  = vals(k);

        row_len(r) = row_len(r) + 1;

        ptr = ptr + 1;
    end

    % fill remaining row_ptr for empty rows at the end
    while current_row <= nrows
        row_ptr(current_row) = ptr;
        current_row = current_row + 1;
    end

end
