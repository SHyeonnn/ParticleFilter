% Systematic Resampling
function [new_particles, new_weights] = systematicResample(particles, weights)
    N = length(weights); 
    new_particles = zeros(size(particles));
    new_weights = ones(N,1)/N;
    cumsum_w = cumsum(weights);
    
    start = rand/N;
    pointers = start:1/N:1;
    j = 1;
    for i = 1:N
        while pointers(i) > cumsum_w(j)
            j = j + 1;
        end
        new_particles(i,:) = particles(j,:);
    end
end