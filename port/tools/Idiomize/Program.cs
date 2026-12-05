// Idiomize: renames the port's C++ style identifiers to .NET conventions, in every build configuration at once.
//
//   Idiomize rename <repo> --kinds <k1,k2,...> [--dry-run] [--report <file>]
//     kinds: fields   instance mX fields and mX properties: _x when private or internal, X otherwise
//            statics  static sX fields: s_x (t_x when [ThreadStatic]) when private or internal, X otherwise
//            consts   cX constants and static readonly fields: X
//            methods  static sX methods: X
//            params   inX, outX, ioX and snake_case parameters: x, camelCase
//            locals   snake_case and cX locals: camelCase (PascalCase for local constants); snake_case local functions: PascalCase
//            enums    enum EX: X
//            aliases  uint8, uint16, uint32, uint64, int32, int64, size_t and the configuration independent XArg aliases: the type
//
//   Idiomize rebind <repo> --projects <a.csproj,b.csproj> [--dry-run]
//     In newly translated projects, which keep the source's names, rebinds references to renamed library members by applying the
//     rename rules forward (mX -> X, a.GetX() -> a.X, EX -> X, ...). Lists what still does not bind.
//
//   Idiomize tokens <repo> <file>
//     Checks that the file differs from its committed version only in comments (tokens and directives equal in every #if branch).
//
//   Idiomize ilcompare <before.dll> <after.dll>
//     Compares the IL of every method body, with string literal operands masked. A pure rename leaves it unchanged.
//
// Roslyn only binds code in active #if branches, so the solution is loaded once per build configuration. Rename decisions are
// a function of the old name and the symbol's kind, so they agree across configurations; a clash found in any configuration
// blocks the rename everywhere. Edits are collected per configuration and unioned.

if (args.Length == 0)
{
	Console.Error.WriteLine("usage: Idiomize rename <repo> --kinds <list> [--dry-run] [--report <file>] | Idiomize ilcompare <a.dll> <b.dll>");
	return 2;
}

if (args[0] == "ilcompare")
	return IlCompare.Run(args[1], args[2]);

if (args[0] == "rebind")
	return await Rebind.RunAsync(args);

if (args[0] == "tokens")
	return TokenCheck.Run(args[1], args[2]);

return await Renamer.RunAsync(args);
