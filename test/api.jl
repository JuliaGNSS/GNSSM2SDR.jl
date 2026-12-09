module APITest

using Test: @test, @testset
import GNSSM2SDR, M2SDRLoop

# The name before and after the last `c` of `s`: ("", "", s) without one.
function rpartition(s::AbstractString, c::Char)
    i = findlast(c, s)
    isnothing(i) ? ("", "", s) : (s[1:prevind(s, i)], string(c), s[nextind(s, i):end])
end

# The API is what the manual's `@docs` blocks document, for both packages: their
# bare names are the exports, their `GNSSM2SDR.`- and `M2SDRLoop.`-qualified ones
# the unexported names a caller writes qualified. The two module names document
# the packages themselves.
@testset "the manual documents the exports bare and the rest qualified" begin
    modules = (GNSSM2SDR = GNSSM2SDR, M2SDRLoop = M2SDRLoop)
    bare = Symbol[]
    qualified = Tuple{Module,Symbol}[]
    for page in readdir(joinpath(@__DIR__, "..", "docs", "src"); join = true)
        endswith(page, ".md") || continue
        in_docs = false
        for line in eachline(page)
            startswith(line, "```") && (in_docs = startswith(line, "```@docs"); continue)
            (in_docs && !isempty(strip(line))) || continue
            name = first(split(strip(line), '('))
            prefix, dot, rest = rpartition(name, '.')
            if isempty(dot)
                Symbol(name) in keys(modules) || push!(bare, Symbol(name))
            else
                push!(qualified, (modules[Symbol(prefix)], Symbol(rest)))
            end
        end
    end
    exported = Symbol[]
    for mod in modules
        append!(exported, filter(n -> n !== nameof(mod), names(mod)))
    end
    @test sort(unique(bare)) == sort(unique(exported))
    @test all(((mod, name),) -> isdefined(mod, name) && name ∉ names(mod), qualified)
    # `Base.Docs.hasdoc` needs Julia 1.11; this is its lookup.
    owner(name) = only(mod for mod in modules if name in names(mod))
    @test all(exported) do name
        haskey(Base.Docs.meta(owner(name)), Base.Docs.Binding(owner(name), name))
    end
    @test all(qualified) do (mod, name)
        haskey(Base.Docs.meta(mod), Base.Docs.Binding(mod, name))
    end
end

end
