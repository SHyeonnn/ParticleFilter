function rangingfromAnchor = Measurement(iter, Npoints, exactPos, AnchorPos, NoiseVar)
    for i=1:iter
        for j=1:Npoints
            measurement(i, j) = sqrt(sum((AnchorPos-exactPos(j, :)).^2)) + sqrt(NoiseVar)*randn;
        end
    end
    rangingfromAnchor = measurement;
end