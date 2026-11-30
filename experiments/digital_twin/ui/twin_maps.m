function w = twin_maps(name)
%TWIN_MAPS Plain-MATLAB digital twin room geometries (replaces 3 JSON map files).

    if nargin < 1 || isempty(name), name = 'workshop'; end
    perim = [-1.95 -1.95 1.95 -1.95; 1.95 -1.95 1.95 1.95; 1.95 1.95 -1.95 1.95; -1.95 1.95 -1.95 -1.95];

    switch lower(strtrim(char(name)))
        case 'workshop'
            segs = [perim;
                -1.70 0.40 -0.55 0.40; -0.55 0.40 -0.55 1.65; -0.55 1.65 -1.05 1.65;
                -1.05 1.65 -1.05 0.90; -1.05 0.90 -1.70 0.90; -1.70 0.90 -1.70 0.40;
                 0.90 -1.65 1.70 -1.65; 1.70 -1.65 1.70 0.25; 1.70 0.25 0.90 0.25; 0.90 0.25 0.90 -1.65;
                -0.15 -1.35 0.25 -1.35; 0.25 -1.35 0.25 -0.95; -0.15 -0.95 -0.15 -1.35];
            w = struct('name', 'Cluttered Workshop', 'halfM', 2.0, 'resM', 0.05, 'rx', 0.70, 'ry', 0.70, 'segments', segs);

        case 'corridor'
            segs = [perim; -0.85 -1.95 -0.85 0.70; 0.85 1.95 0.85 -0.70;
                -0.25 0.55 0.25 0.55; 0.25 0.55 0.25 1.05; 0.25 1.05 -0.25 1.05; -0.25 1.05 -0.25 0.55];
            w = struct('name', 'Corridor & Pillar Maze', 'halfM', 2.0, 'resM', 0.05, 'rx', 1.15, 'ry', 0.55, 'segments', segs);

        case 'lab'
            segs = [perim;
                 0.55 0.65 1.45 0.65; 1.45 0.65 1.45 1.25; 1.45 1.25 0.55 1.25; 0.55 1.25 0.55 0.65;
                -1.50 -1.35 -0.65 -1.35; -0.65 -1.35 -0.65 -0.80; -0.65 -0.80 -1.50 -0.80; -1.50 -0.80 -1.50 -1.35;
                 0.65 -1.15 1.05 -1.15; 1.05 -1.15 1.05 -0.75; 1.05 -0.75 0.65 -0.75; 0.65 -0.75 0.65 -1.15;
                -1.25 0.70 -0.85 0.70; -0.85 0.70 -0.85 1.10; -0.85 1.10 -1.25 1.10; -1.25 1.10 -1.25 0.70];
            w = struct('name', 'Lab Furniture Room', 'halfM', 2.0, 'resM', 0.05, 'rx', 0.85, 'ry', 0.45, 'segments', segs);

        otherwise
            error('TWIN:UnknownMap', 'Use workshop, corridor, or lab (got "%s").', char(name));
    end
end
