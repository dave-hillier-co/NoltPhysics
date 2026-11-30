using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;

// Checks that an edit changed only comments: the file's tokens and preprocessor directives equal those of the committed version,
// parsed under several symbol sets so that text in every #if branch is compared as code.
static class TokenCheck
{
	static readonly string[][] sSymbolSets =
	[
		["DEBUG", "JPH_USE_NEON", "JPH_ENABLE_ASSERTS", "JPH_DEBUG_RENDERER", "JPH_CROSS_PLATFORM_DETERMINISTIC", "NOLT_APPS", "NOLT_GAUSSIAN_ELIMINATION", "NOLT_MATH_TYPES"],
		["JPH_USE_SSE", "JPH_USE_SSE4_1", "JPH_USE_SSE4_2", "JPH_USE_AVX", "JPH_USE_AVX2", "JPH_USE_AVX512", "JPH_USE_LZCNT", "JPH_USE_TZCNT", "JPH_USE_FMADD", "JPH_USE_F16C", "JPH_DOUBLE_PRECISION", "JPH_DEBUG", "JPH_IF_DEBUG_RENDERER"],
		[],
		["JPH_USE_SSE"],
	];

	public static int Run(string inRepo, string inFile)
	{
		string path = Path.GetFullPath(inFile);
		string rel = Path.GetRelativePath(Path.GetFullPath(inRepo), path);
		var psi = new System.Diagnostics.ProcessStartInfo("git", $"-C \"{inRepo}\" show HEAD:\"{rel}\"") { RedirectStandardOutput = true };
		using var proc = System.Diagnostics.Process.Start(psi)!;
		string before = proc.StandardOutput.ReadToEnd();
		proc.WaitForExit();
		if (proc.ExitCode != 0)
		{
			Console.WriteLine($"FAIL: {rel} is not in HEAD");
			return 1;
		}
		string after = File.ReadAllText(path);
		foreach (string[] symbols in sSymbolSets)
		{
			var options = CSharpParseOptions.Default.WithLanguageVersion(LanguageVersion.Preview).WithPreprocessorSymbols(symbols);
			var a = Stream(CSharpSyntaxTree.ParseText(before, options));
			var b = Stream(CSharpSyntaxTree.ParseText(after, options));
			int n = Math.Min(a.Count, b.Count);
			for (int i = 0; i < n; ++i)
			{
				if (a[i].Text != b[i].Text)
				{
					Console.WriteLine($"FAIL: code changed at line {b[i].Line + 1}: '{a[i].Text}' became '{b[i].Text}' (symbols: {string.Join(",", symbols)})");
					return 1;
				}
			}
			if (a.Count != b.Count)
			{
				Console.WriteLine($"FAIL: code changed: {a.Count} tokens before, {b.Count} after (symbols: {string.Join(",", symbols)})");
				return 1;
			}
		}
		Console.WriteLine($"OK: {rel} changed only in comments");
		return 0;
	}

	// Tokens and preprocessor directives, in order
	static List<(string Text, int Line)> Stream(SyntaxTree inTree)
	{
		var result = new List<(string, int)>();
		foreach (SyntaxToken token in inTree.GetRoot().DescendantTokens(descendIntoTrivia: false))
		{
			foreach (SyntaxTrivia trivia in token.LeadingTrivia)
				if (trivia.IsDirective)
					result.Add((trivia.ToString().Trim(), trivia.GetLocation().GetLineSpan().StartLinePosition.Line));
			if (!token.IsKind(SyntaxKind.EndOfFileToken))
				result.Add((token.Text, token.GetLocation().GetLineSpan().StartLinePosition.Line));
		}
		return result;
	}
}
